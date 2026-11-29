#!/usr/bin/env python3
"""主机端检测节点：订阅压缩图 -> YOLOv8 推理 -> HTTP/WebSocket 推流。

============================================================================
【这个文件在整个系统里的位置】

    Pi（cam_node）──DDS/网线──► 【本节点】──WebSocket──► 浏览器
        采集+压缩              解压+推理+推流            画框+显示

它是唯一"看得懂画面"的环节。前面只负责搬运，后面只负责显示。

============================================================================
【为什么这个节点是 Python（其余节点是 C++）】

    YOLOv8 的推理链是 ultralytics + PyTorch。试过用 C++ 等价替换——
    OpenCV 4.6 的 dnn 模块解析不了 YOLOv8 检测头（Add 广播断言失败，
    简化图后又在 forward 阶段炸），ONNX Runtime 的 C++ 开发包在离线环境
    里也拿不到头文件。强行替换会把一个稳定跑通的链路变成维护负担，
    所以推理节点保留 Python，把能拿到的收益（Pi 端采集）放到 C++ 里。

============================================================================
【架构：一个进程里跑着三套不同节奏的东西】

    本进程内三条线（这是理解本文件的关键）：
      1. rclpy 节点（worker 线程里 spin）：订阅 /image_raw/compressed
         回调只做一件事 —— 解码后覆盖 self.frame，绝不在回调里推理
      2. worker 线程：spin 一次 -> 取最新帧 -> 推理 -> 结果写进共享槽 Hub
      3. uvicorn（主线程 asyncio）：每个 WebSocket 客户端轮询 Hub 的版本号，
         版本变了就把"最新那帧"发出去

    为什么要分三条线：
      ROS 回调是同步的，推理要 17ms。如果直接在回调里推理，executor 会被占住，
      DDS 队列开始堆积，延迟越滚越大（就是旧方案 956ms 的成因）。
      所以回调只存不处理，把 CPU 密集的活挪到独立线程。

【为什么推理只做一次】

    推理 17ms 一帧，如果每个浏览器连接都独立推理一遍，3 个人看就是 3 倍 CPU。
    所以用「单一 worker 更新共享槽 + 所有客户端读同一份」的广播模型：
    开 1 个网页和开 10 个网页，CPU 占用几乎一样。

【消息格式（二进制，一帧一条）】

    [4 字节 uint32 小端 = header 长度 N][N 字节 UTF-8 JSON][JPEG 字节]
    header 里带 w/h 和检测框坐标（原图像素坐标），前端按同一帧画框，
    因此框和画面在物理上不可能错位 —— 这是选这个协议的唯一理由。
    如果用两条独立通道（一条发图、一条发框），网络抖动就会让框画在上一帧的位置上。

【用法】

    ros2 run vision_detect detect_node            # 需要 venv 提供 torch/ultralytics
    scripts/host/start_detect.sh                  # 封装好的启动脚本（推荐）
    浏览器打开 http://<主机IP>:8000
"""

# ---------- 标准库 ----------
import asyncio      # WebSocket 端点的异步循环、sleep
import json         # header 序列化
import os           # 路径拼接、取文件大小
import struct       # struct.pack('<I', n)：把长度打成 4 字节小端
import threading    # worker 线程
import time         # perf_counter（测推理耗时）、time()（算端到端延迟）

# ---------- 第三方 ----------
import cv2          # 解码 JPEG、重新编码 JPEG（工具，不负责识别）
import numpy as np  # bytes -> ndarray，再交给 cv2.imdecode
import rclpy        # ROS 2 的 Python 客户端库
import uvicorn      # ASGI 服务器，跑 FastAPI
from fastapi import FastAPI, WebSocket, WebSocketDisconnect
from fastapi.responses import FileResponse                  # 直接返回 HTML 文件
from rclpy.node import Node                                 # 节点基类
from rclpy.parameter import Parameter                       # 用来声明"空整数数组"参数
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CompressedImage                 # 与 Pi 端发布的消息类型一致


# ============================================================================
# FrameSource：ROS 侧的节点。名字叫"源"，因为它对外只提供"最新一帧"
# ============================================================================
class FrameSource(Node):
    """订阅压缩图像，只保留最新一帧；推理放在 worker 线程里做。"""

    def __init__(self):
        super().__init__('vision_detect')   # 节点名，ros2 node list 可见
        self._declare_params()               # 先读参数，后面要用到 topic/model

        # ---- 订阅 ----
        # BEST_EFFORT + depth 1：和发布端（Pi 的 cam_node）保持一致。
        # 两端 QoS 不匹配时 ROS 2 会直接不建立连接（日志里能看到 incompatible QoS），
        # 这是新手最容易卡的坑之一。
        # depth=1 的含义：缓存里只留一帧，来新帧就把旧的丢掉。
        qos = QoSProfile(
            depth=1,
            history=HistoryPolicy.KEEP_LAST,
            reliability=ReliabilityPolicy.BEST_EFFORT,
        )
        self.sub = self.create_subscription(
            CompressedImage, self.topic, self._on_img, qos
        )

        # ---- 加载模型 ----
        # torch 的线程数必须在加载模型之前设，否则不生效（模型内部的线程池已经建好了）
        import torch

        torch.set_num_threads(self.threads)
        from ultralytics import YOLO

        self.model = YOLO(self.model_path)   # 这一步会加载权重并做一次预热，耗时 1~3 秒
        self.get_logger().info(
            f'订阅 {self.topic} | 模型 {self.model_path} | imgsz {self.imgsz} | '
            f'conf {self.conf} | classes {self.classes or "全部"}'
        )

        # ---- 运行时状态 ----
        self.frame = None        # 最新一帧（BGR 的 numpy 数组），None 表示还没有
        self.stamp = 0.0         # 这一帧的采集时间戳（来自 Pi 的时钟）
        self.n_recv = 0          # 累计收到的帧数，只增不减，给 /health 用
        self.n_proc = 0          # 本统计窗口内处理的帧数（每秒清零一次）
        self.fps = 0.0           # 实际处理帧率
        self._t_last = time.monotonic()   # 上一统计窗口的时间点

    def _declare_params(self):
        """所有可调项都是 ROS 参数，改 config/detect.yaml 即可，不用改代码。"""
        gp = self.declare_parameter   # 起个别名，下面一行一个参数不至于太长
        self.topic = gp('topic', '/image_raw/compressed').value
        # expanduser：把 "~/yolov8n.pt" 展开成 "/home/xxx/yolov8n.pt"。
        # ROS 参数里写 ~ 不会被 shell 展开，必须自己处理。
        self.model_path = os.path.expanduser(gp('model', '~/yolov8n.pt').value)
        self.imgsz = gp('imgsz', 640).value      # 推理输入尺寸，YOLOv8 默认 640
        self.conf = gp('conf', 0.4).value        # 置信度阈值，低于它的框直接不要
        self.iou = gp('iou', 0.7).value          # NMS 的 IoU 阈值，控制重叠框合并
        self.quality = gp('quality', 80).value   # 推给浏览器的 JPEG 质量
        self.threads = gp('threads', 8).value    # torch 线程数，一般给物理核数
        self.port = gp('port', 8000).value       # HTTP 端口
        self.bind = gp('bind', '0.0.0.0').value  # 监听地址，0.0.0.0 表示局域网可访问
        # 声明为整数数组而不给默认值：空数组表示不限类别。
        # 注意不能写 gp('classes', [])：rclpy 无法从 Python 空列表推断类型，
        # 会抛 InvalidParameterTypeException。必须显式指定 Parameter.Type.INTEGER_ARRAY。
        classes = gp('classes', Parameter.Type.INTEGER_ARRAY).value
        self.classes = [int(c) for c in classes] if classes else None

        # 权重不存在就早点死，别等第一个 WebSocket 客户端连上来才发现
        if not os.path.isfile(self.model_path):
            raise SystemExit(f'找不到模型 {self.model_path}')

    def _on_img(self, msg):
        """消息回调 —— 全链路唯一要求"必须快"的地方。"""
        # 回调里只解码并覆盖 —— 绝不在这里跑推理，否则 executor 被占住就积压。
        # 解码约 1~2ms，推理 17ms，差一个数量级，这个界限必须守住。
        #
        # bytes(msg.data) 把 ROS 的 uint8[] 转成 bytes，np.frombuffer 零拷贝映射成数组，
        # cv2.imdecode 再解码成 HxWx3 的 BGR 图。
        buf = np.frombuffer(bytes(msg.data), dtype=np.uint8)
        img = cv2.imdecode(buf, cv2.IMREAD_COLOR)   # IMREAD_COLOR：强制三通道，去掉 alpha
        if img is None:
            return   # 半帧/损坏的 JPEG，直接丢
        self.frame = img   # 覆盖式赋值：旧帧没人要，直接被 GC
        # 把 sec + nanosec 合成浮点秒，和 time.time() 同一尺度，方便相减算延迟
        self.stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        self.n_recv += 1

    def process(self):
        """取最新帧推理一次。返回 (jpeg_bytes, header_dict) 或 None。"""
        img = self.frame
        if img is None:
            return None      # 还没有帧（刚启动，或 Pi 没在发）
        stamp = self.stamp
        # 取走即清空：处理这帧的 17ms 期间如果来了新帧，会写到 self.frame 上，
        # 不会被这次处理覆盖，也不会被丢掉。这是"永远处理最新帧"的实现方式。
        self.frame = None

        # ---- 推理 ----
        # 用 perf_counter 而不是 time()：它是单调高精度计时器，不受系统改时间影响
        t0 = time.perf_counter()
        res = self.model.predict(
            img,              # 直接喂 BGR 原图，ultralytics 内部自己做 letterbox 缩放
            imgsz=self.imgsz,
            conf=self.conf,
            iou=self.iou,
            classes=self.classes,   # None = 全部 80 类
            verbose=False,          # 关掉每次推理都刷屏的输出
        )
        infer_ms = (time.perf_counter() - t0) * 1000.0

        # ---- 把结果整理成 JSON 友好的结构 ----
        # res 是列表（支持批量），这里只传了一张图，所以取 res[0]
        r = res[0]
        dets = []
        for b in r.boxes:   # 每个 b 是一个检测框，字段都是 tensor
            # xyxy[0] 是 [x1, y1, x2, y2]，坐标单位是原图像素（ultralytics 会自动还原缩放）
            x1, y1, x2, y2 = (float(v) for v in b.xyxy[0].tolist())
            cid = int(b.cls[0])          # 类别编号 0~79
            dets.append(
                {
                    'x1': round(x1, 1),      # 保留 1 位小数就够，能省一半 JSON 体积
                    'y1': round(y1, 1),
                    'x2': round(x2, 1),
                    'y2': round(y2, 1),
                    'cls': cid,              # 数字，前端用它算颜色
                    'name': r.names[cid],    # 人可读的名字，如 'person'
                    'conf': round(float(b.conf[0]), 3),
                }
            )

        # ---- 重新压缩 ----
        # 发原图（不画框），框交给前端画：矢量清晰、可交互、不必服务端改像素。
        # 服务端画框还有一个坏处：图像被重新编码一次，画质会二次损失。
        ok, buf = cv2.imencode(
            '.jpg', img, [int(cv2.IMWRITE_JPEG_QUALITY), self.quality]
        )
        if not ok:
            return None

        # ---- 统计帧率 ----
        # 每满 1 秒更新一次：fps = 这一秒处理了几帧
        self.n_proc += 1
        now = time.monotonic()
        dt = now - self._t_last
        if dt >= 1.0:
            self.fps = self.n_proc / dt
            self.n_proc = 0
            self._t_last = now

        # ---- 组装 header ----
        header = {
            'w': int(img.shape[1]),      # 宽，前端用它校验 canvas 尺寸
            'h': int(img.shape[0]),      # 高
            'dets': dets,                # 检测框列表
            'fps': round(self.fps, 1),               # 处理帧率（不是摄像头原始帧率）
            'infer_ms': round(infer_ms, 1),          # 推理耗时
            # 端到端延迟 = 现在 - 采集时刻。依赖两台机器时钟同步（chrony），
            # 不同步时这个数会偏成几十秒甚至负数，只能看相对变化。
            'lat_ms': round((time.time() - stamp) * 1000.0, 1),
            'n': self.n_recv,            # 累计收帧数，前端没用，调试时看
        }
        return buf.tobytes(), header


# ============================================================================
# Hub：一个只放一份结果的共享槽
#
# 为什么需要在中间放这个东西：
#   worker 线程往里面写，N 个 WebSocket 协程从里面读。
#   Python 的赋值是原子的（GIL 保证），所以这里不需要加锁。
#   用"版本号"而不是队列，是为了让慢客户端自动跳过中间帧，而不是补播。
# ============================================================================
class Hub:
    """推理结果的共享槽。worker 写，WebSocket 客户端读。"""

    def __init__(self):
        self.jpeg = None      # 最新一帧的 JPEG 字节
        self.header = b''     # 最新一帧的 header（已序列化成 UTF-8 bytes）
        self.ver = 0          # 版本号，每写一次 +1；客户端靠它判断"有没有新帧"

    def put(self, jpeg, header):
        # 顺序很重要：先写 header 和 jpeg，最后才递增 ver。
        # 反过来的话，客户端可能看到新 ver 却读到旧数据（读到 None 也会崩）。
        self.header = json.dumps(header, ensure_ascii=False).encode('utf-8')
        self.jpeg = jpeg
        self.ver += 1

    def pack(self):
        """按协议拼成一条二进制消息：[4B 长度][header][jpeg]"""
        # '<I' 表示小端无符号 32 位整数。选小端是因为浏览器端
        # DataView.getUint32(0, true) 的第二个参数 true 就是"小端"，两边对齐。
        return struct.pack('<I', len(self.header)) + self.header + self.jpeg


# ============================================================================
# 前端页面的路径
# ============================================================================
def index_html_path():
    """优先用安装目录下的前端文件，开发态回退到源码目录。"""
    # colcon build --symlink-install 时两者其实指向同一个文件；
    # 但直接跑源码（不安装）时就只能靠回退路径。
    try:
        from ament_index_python.packages import get_package_share_directory

        return os.path.join(
            get_package_share_directory('vision_detect'), 'web', 'index.html'
        )
    except Exception:
        here = os.path.dirname(os.path.abspath(__file__))
        return os.path.join(here, 'web', 'index.html')


# ============================================================================
# FastAPI 应用：三个端点，加起来不到 30 行
# ============================================================================
def build_app(src, hub, page):
    app = FastAPI(title='YOLO 实时检测')

    @app.get('/')
    def index():
        """返回那唯一一个 HTML 页面。"""
        return FileResponse(page)

    @app.get('/health')
    def health():
        """健康检查：脚本和监控靠它判断"服务活着 + 有没有在收帧"。
        frames 不涨 = Pi 那边没发；frames 涨但页面黑 = 浏览器侧问题。"""
        return {'ok': True, 'frames': src.n_recv, 'ver': hub.ver}

    @app.websocket('/ws')
    async def ws_endpoint(ws: WebSocket):
        await ws.accept()   # 完成 WebSocket 握手的最后一步
        last = -1           # 这个客户端上次发出去的版本号，-1 保证第一轮必发
        try:
            while True:
                # 有新帧才发。ver != last 说明 Hub 被 worker 更新过。
                if hub.ver != last and hub.jpeg is not None:
                    last = hub.ver
                    await ws.send_bytes(hub.pack())   # 一次调用发完整条消息，不分片
                # 8ms 轮询：比 20fps 的帧间隔（50ms）短一个数量级，
                # 新增延迟上限 8ms，换来推流线程几乎不占 CPU（对比忙等）。
                await asyncio.sleep(0.008)
        except (WebSocketDisconnect, RuntimeError):
            # 浏览器关页面 / 网络断开会走到这里。正常退出，不用报错。
            pass

    return app


# ============================================================================
# main：把三条线接起来
# ============================================================================
def main(args=None):
    rclpy.init(args=args)      # 初始化 DDS（和 C++ 节点可以共用同一个域）
    src = FrameSource()        # 读参数、订阅、加载模型
    hub = Hub()

    page = index_html_path()
    if not os.path.isfile(page):
        src.get_logger().error(f'找不到前端页面 {page}')
        rclpy.shutdown()
        return 1

    # ---- 第二条线：worker 线程 ----
    def worker():
        while rclpy.ok():
            try:
                # spin_once 处理一次待处理回调（就是 _on_img），最多等 20ms。
                # 用 spin_once 而不是 spin，是因为我们还要在同一线程做推理 ——
                # spin() 会一直阻塞在回调循环里，永远走不到下面的 process()。
                rclpy.spin_once(src, timeout_sec=0.02)
            except Exception:
                break   # 常见原因是 rclpy 正在关闭，此时退出线程即可
            out = src.process()   # 有帧就推理，没帧返回 None
            if out:
                hub.put(*out)     # 写进共享槽，所有 WebSocket 客户端自动看到

    # daemon=True：主线程退出时这个线程跟着结束，不会挂住进程
    threading.Thread(target=worker, daemon=True).start()
    src.get_logger().info(f'网页服务已启动：http://{src.bind}:{src.port}')

    # ---- 第三条线：主线程跑 uvicorn ----
    # 放在最后是因为 uvicorn.run 会阻塞主线程，直到收到 Ctrl-C。
    try:
        uvicorn.run(build_app(src, hub, page), host=src.bind, port=src.port,
                    log_level='warning')   # warning 级别：不刷每个 HTTP 请求的日志
    except KeyboardInterrupt:
        pass
    finally:
        # try_shutdown 而不是 shutdown：如果 rclpy 已经被别的路径关掉了，
        # shutdown 会抛异常，把退出码搞乱。try_shutdown 更安静。
        rclpy.try_shutdown()
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
