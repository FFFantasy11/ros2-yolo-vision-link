#!/usr/bin/env python3
"""主机端检测节点：订阅压缩图 -> YOLOv8 推理 -> HTTP/WebSocket 推流。

============================================================================
【这个文件在整个系统里的位置】

    Pi（cam_node）──DDS/网线──► 【本节点】──WebSocket──► 浏览器
        采集+压缩              解压+推理+推流            画框+显示

    Pi（imu_node）──/imu/data_raw──► madgwick ──/imu/data──► 【本节点】──► 浏览器 3D 立方体

它是唯一"看得懂画面"的环节。前面只负责搬运，后面只负责显示。
IMU 那一路只做"转发 + 换单位"（四元数 -> 欧拉角），姿态解算在 madgwick 里完成。

【为什么姿态要挤进图像的消息里，而不是自己开一条通道】

    网页要同时显示"画面里的东西"和"机器人的姿态"，两者必须对得上时刻。
    如果各走一条通道，网络一抖动，立方体的姿态就会比画面快或慢半拍，
    调试时会误判成"姿态解算有问题"。
    所以主路径是：图像的 header 里带一份当前姿态，天然同帧。
    另有一条纯文本的姿态消息只做兜底 —— 摄像头没接/断了的时候立方体还能动，
    否则页面一片黑 + 立方体僵住，很难判断到底是哪一个坏了。

============================================================================
【IMU 数据的来源与坐标系】

    订阅的是 /imu/data（madgwick 融合后的姿态），不是 /imu/data_raw。
    后者只有角速度和加速度，没有姿态；拿它当姿态用只会得到一条乱跳的曲线。

    frame_id = imu_link，world frame = ENU（东-北-天，madgwick 的 world_frame:=enu）。
    也就是说四元数描述的是"传感器本体相对东北天"的旋转：
    IMU 平放时 z 轴朝天，四元数接近单位。传感器倒着装就会显示成倒的 —— 这不是 bug，
    前端因此提供了"置零"按钮，安装好之后按一下，以当前方向作为零位。

    yaw 没有绝对参考：MPU6050 是六轴、没有磁力计，偏航角靠陀螺积分，
    会随时间缓慢漂移。roll/pitch 被重力约束住，是可信的。

============================================================================
【为什么这个节点是 Python（其余节点是 C++）】

    YOLOv8 的推理链是 ultralytics + PyTorch。试过用 C++ 等价替换——
    OpenCV 4.6 的 dnn 模块解析不了 YOLOv8 检测头（Add 广播断言失败，
    简化图后又在 forward 阶段炸），ONNX Runtime 的 C++ 开发包在离线环境
    里也拿不到头文件。强行替换会把一个稳定跑通的链路变成维护负担，
    所以推理节点保留 Python，把能拿到的收益（Pi 端采集）放到 C++ 里。

============================================================================
【架构：一个进程里跑着不同节奏的三条线程】

    本进程内三条线程（这是理解本文件的关键）：
      1. worker 线程：spin_once 只驱动图像订阅 /image_raw/compressed（回调只
         解码并覆盖 self.frame，绝不在回调里推理）-> 取最新帧推理 -> 写 Hub
      2. imu-rx 线程：独立节点 ImuReceiver + 独立 SingleThreadedExecutor，只收
         /imu/data（100Hz）。不经过 worker 的 spin_once，所以推理 100ms 期间
         姿态缓存仍按 100Hz 刷新，不再被图像回调挤到 4~6Hz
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

【消息格式（二进制，一帧一条 + 一种纯文本帧）】

    ① 二进制帧（图像）：
       [4 字节 uint32 小端 = header 长度 N][N 字节 UTF-8 JSON][JPEG 字节]
       header 里带 w/h、检测框坐标、以及 imu 姿态（若有）。
       前端按同一帧画框，因此框和画面在物理上不可能错位 —— 这是选这个协议的唯一理由。
       如果用两条独立通道（一条发图、一条发框），网络抖动就会让框画在上一帧的位置上。

    ② 文本帧（只有姿态，没有图）：
       {"imu": {q:[x,y,z,w], rpy:[deg,deg,deg], age:ms}}
       只在"没有新图像"时发（摄像头没接、断了、或 Pi 停机），约 30Hz。

【用法】

    ros2 run vision_detect detect_node            # 需要 venv 提供 torch/ultralytics
    scripts/host/start_detect.sh                  # 封装好的启动脚本（推荐）
    浏览器打开 http://<主机IP>:8000
"""

# ---------- 标准库 ----------
import asyncio      # WebSocket 端点的异步循环、sleep
import json         # header 序列化
import math         # 四元数 -> 欧拉角（atan2 / asin）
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
from rclpy.executors import SingleThreadedExecutor           # 给 IMU 接收线程单独建执行器
from rclpy.node import Node                                 # 节点基类
from rclpy.parameter import Parameter                       # 用来声明"空整数数组"参数
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CompressedImage, Imu             # 与 Pi 端发布的消息类型一致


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

        # ---- IMU 姿态状态（订阅本身由独立线程的 ImuReceiver 负责） ----
        # 不把 IMU 订阅挂在本节点的 spin_once 上：worker 做一次推理约 100ms，
        # 这期间 spin_once 不跑；若和图像共用同一个 spin，100Hz 姿态会被图像
        # 抢到只剩 4~6Hz。拆成独立节点 + 独立执行器后，本对象下面三个字段
        # 由 imu-rx 线程写、worker 与 /health 读（元组/整数赋值在 GIL 下安全）。
        self.imu_q = None       # 最新四元数 (x, y, z, w)，None = 还没收到
        self.imu_t = 0.0        # 收到时刻（monotonic 秒），用来算数据有多旧
        self.n_imu = 0          # 累计收到的姿态消息数
        self.t_proc = 0.0       # 上一次成功处理图像的时刻，判断"图像是不是断了"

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
        # IMU 姿态：默认订阅融合后的话题（madgwick 的输出）。
        # 有人只想要画面时可以把 use_imu 设成 false，它就不再建这个订阅。
        self.use_imu = gp('use_imu', True).value
        self.imu_topic = gp('imu_topic', '/imu/data').value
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

    def _on_imu(self, msg):
        """姿态回调 —— 100Hz，所以只存四元数，欧拉角留到打包时再算。

        为什么不在这里就算好欧拉角：
          process() 每帧只调用一次（20Hz），而这里 100Hz。
          存元组 + 存时间戳一共两次赋值，比算三次 atan2 便宜得多，
          也不会让 100Hz 的回调去抢 worker 线程的时间。
        """
        q = msg.orientation
        # 融合节点刚启动、还没被重力修正过的头几帧，四元数是全零。
        # 全零不是合法姿态（模长 0），拿去算欧拉角会得到一堆 NaN。
        if q.w == 0.0 and q.x == 0.0 and q.y == 0.0 and q.z == 0.0:
            return
        # 元组赋值在 CPython 里是原子的（GIL 保证），worker 线程读到的一定是
        # 完整的三个数，不会读到"一半新一半旧"。
        self.imu_q = (q.x, q.y, q.z, q.w)
        self.imu_t = time.monotonic()
        self.n_imu += 1

    @staticmethod
    def _quat_to_euler(qx, qy, qz, qw):
        """四元数 -> [roll, pitch, yaw]，单位度。

        顺序是 ZYX（航空惯用的 roll-pitch-yaw）：先绕本体 X 滚转，
        再绕 Y 俯仰，最后绕 Z 偏航。这不是唯一约定，前端必须用同一套，
        否则数字和立方体的朝向会对不上。
        """
        # roll：绕 X 轴
        sinr = 2.0 * (qw * qx + qy * qz)
        cosr = 1.0 - 2.0 * (qx * qx + qy * qy)
        roll = math.atan2(sinr, cosr)

        # pitch：绕 Y 轴。asin 的定义域是 [-1, 1]，浮点误差可能算出 1.0000000002，
        # 不夹一下会抛 ValueError，整个节点直接挂掉。
        sinp = max(-1.0, min(1.0, 2.0 * (qw * qy - qz * qx)))
        pitch = math.asin(sinp)

        # yaw：绕 Z 轴
        siny = 2.0 * (qw * qz + qx * qy)
        cosy = 1.0 - 2.0 * (qy * qy + qz * qz)
        yaw = math.atan2(siny, cosy)

        return [round(math.degrees(v), 2) for v in (roll, pitch, yaw)]

    def imu_payload(self):
        """打包成前端直接用的小对象；没数据或数据太旧时返回 None。

        "太旧"的判据是 1 秒：IMU 是 100Hz，正常情况下间隔 10ms。
        如果 1 秒都没收到，说明 Pi 掉线或 madgwick 挂了，
        这时候继续把最后一个姿态推给前端，会让人以为传感器还在工作。
        """
        if self.imu_q is None:
            return None
        age_ms = (time.monotonic() - self.imu_t) * 1000.0
        if age_ms > 1000.0:
            return None
        qx, qy, qz, qw = self.imu_q
        return {
            # 保留 5 位小数：四元数精度已经远超 MPU6050 的实际噪声（约 0.1°），
            # 多写几位只增加 JSON 体积。
            'q': [round(qx, 5), round(qy, 5), round(qz, 5), round(qw, 5)],
            'rpy': self._quat_to_euler(qx, qy, qz, qw),
            'age': round(age_ms, 1),
        }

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
        # 姿态和这一帧一起发出去 —— 前端因此不需要自己做时钟对齐。
        # 没有 IMU 时这个键就不出现，前端按"IMU 不可用"处理（立方体变灰）。
        imu = self.imu_payload()
        if imu is not None:
            header['imu'] = imu
        # 记一下"图像是活的"。worker 用它决定要不要启用文本帧兜底 ——
        # 图像正常时不发文本帧，省带宽也省前端主线程。
        self.t_proc = time.monotonic()
        return buf.tobytes(), header


# ============================================================================
# ImuReceiver：只在独立线程里 spin 的姿态接收节点
#
# 为什么不把 IMU 订阅继续挂在 FrameSource 上：
#   一个节点只能被一个执行器 spin。worker 的 spin_once(src) 既要执行图像回调，
#   又要跑 100ms 推理，推理期间姿态回调完全执行不了；100Hz 的 /imu/data 在
#   depth=1 队列里不断互相覆盖，实测只有 4~6 次/秒真正写进 self.imu_q。
#   拆成独立节点后，imu-rx 线程只跑 _on_imu（每次不到 1ms），能稳定接收 100Hz，
#   与图像采集、推理互不抢调度机会。
# ============================================================================
class ImuReceiver(Node):
    """只订阅 IMU 姿态；由 main 中的 imu-rx 线程用独立执行器驱动。"""

    def __init__(self, topic, on_imu):
        super().__init__('vision_imu_rx')
        # BEST_EFFORT + depth=1：与 FrameSource 原来给 IMU 的 QoS 一致，兼容
        # RELIABLE 发布端且只保留最新一条（旧姿态没有价值）。
        qos = QoSProfile(
            depth=1,
            history=HistoryPolicy.KEEP_LAST,
            reliability=ReliabilityPolicy.BEST_EFFORT,
        )
        self.sub = self.create_subscription(Imu, topic, on_imu, qos)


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
        self.imu_msg = None   # 只有姿态的那条文本消息（摄像头没数据时用）
        self.imu_ver = 0      # 姿态版本号，和图像版本号分开数

    def put(self, jpeg, header):
        # 顺序很重要：先写 header 和 jpeg，最后才递增 ver。
        # 反过来的话，客户端可能看到新 ver 却读到旧数据（读到 None 也会崩）。
        self.header = json.dumps(header, ensure_ascii=False).encode('utf-8')
        self.jpeg = jpeg
        self.ver += 1

    def put_imu(self, imu):
        """单独更新姿态。json.dumps 返回 str，WebSocket 文本帧正好收 str。"""
        self.imu_msg = json.dumps({'imu': imu}, ensure_ascii=False)
        self.imu_ver += 1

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
        frames 不涨 = Pi 那边没发；frames 涨但页面黑 = 浏览器侧问题。
        imu 不涨 = madgwick 没起或 /imu/data 被 whitelist 过滤掉了。"""
        return {'ok': True, 'frames': src.n_recv, 'ver': hub.ver, 'imu': src.n_imu}

    @app.websocket('/ws')
    async def ws_endpoint(ws: WebSocket):
        await ws.accept()   # 完成 WebSocket 握手的最后一步
        last = -1           # 这个客户端上次发出去的版本号，-1 保证第一轮必发
        last_imu = -1       # 姿态版本号，单独记
        try:
            while True:
                # 有新帧才发。ver != last 说明 Hub 被 worker 更新过。
                if hub.ver != last and hub.jpeg is not None:
                    last = hub.ver
                    await ws.send_bytes(hub.pack())   # 一次调用发完整条消息，不分片
                # 只有在"没有新图像"时才会走到这里（worker 那边保证二者互斥），
                # 所以正常人看视频时这里不会额外发东西，不占带宽。
                if hub.imu_ver != last_imu and hub.imu_msg is not None:
                    last_imu = hub.imu_ver
                    await ws.send_text(hub.imu_msg)
                # 8ms 轮询：比 20fps 的帧间隔（50ms）短一个数量级，
                # 新增延迟上限 8ms，换来推流线程几乎不占 CPU（对比忙等）。
                await asyncio.sleep(0.008)
        except (WebSocketDisconnect, RuntimeError):
            # 浏览器关页面 / 网络断开会走到这里。正常退出，不用报错。
            pass

    return app


# ============================================================================
# main：把各条线接起来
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

    # ---- 独立的 IMU 接收线程 ----
    # 用单独的节点与执行器跑姿态订阅，和图像/推理完全解耦。
    if src.use_imu:
        imu_node = ImuReceiver(src.imu_topic, src._on_imu)

        def imu_worker():
            executor = SingleThreadedExecutor()
            executor.add_node(imu_node)
            try:
                executor.spin()
            except Exception:
                pass   # 进程退出 / rclpy 关闭时 spin 会抛异常，安静结束即可

        threading.Thread(target=imu_worker, daemon=True, name='imu-rx').start()

    # ---- 第二条线：worker 线程（只接收图像回调 + 推理） ----
    def worker():
        imu_push_t = 0.0   # 上次单独推姿态的时刻
        while rclpy.ok():
            try:
                # spin_once 只处理本节点（图像）的回调，最多等 20ms。
                # 用 spin_once 而不是 spin，是因为我们还要在同一线程做推理 ——
                # spin() 会一直阻塞在回调循环里，永远走不到下面的 process()。
                # IMU 订阅在独立节点上，不会被推理挡住。
                rclpy.spin_once(src, timeout_sec=0.02)
            except Exception:
                break   # 常见原因是 rclpy 正在关闭，此时退出线程即可
            out = src.process()   # 有帧就推理，没帧返回 None
            now = time.monotonic()
            if out:
                hub.put(*out)     # 写进共享槽，所有 WebSocket 客户端自动看到
            elif now - src.t_proc > 0.5 and now - imu_push_t >= 0.033:
                # 图像已经断了半秒以上（摄像头没接 / Pi 掉线 / 只跑 IMU），
                # 这时才启用文本帧单独推姿态。
                #
                # 为什么门槛是 0.5 秒而不是"这一轮没图像"：
                #   图像是 20fps，两帧之间本来就有 50ms 空档，worker 每轮都会
                #   走到这里。按"本轮没图像"判断的话，会变成 30Hz 文本帧和
                #   20Hz 图像帧交替发送 —— 数据没错，但纯属浪费。
                #   0.5 秒能排除正常抖动，又足够快地接管。
                #
                # 不推的话立方体会僵在最后一个姿态，看上去像 IMU 也坏了 ——
                # 而实际上画面和姿态是两个独立的故障点，得能分开诊断。
                imu = src.imu_payload()
                if imu is not None:
                    hub.put_imu(imu)
                    imu_push_t = now

    # daemon=True：主线程退出时这个线程跟着结束，不会挂住进程
    threading.Thread(target=worker, daemon=True).start()
    if src.use_imu:
        src.get_logger().info(f'姿态来源 {src.imu_topic}（网页 3D 立方体用）')
    else:
        src.get_logger().warn('use_imu=false：网页 3D 视图会一直显示"无 IMU"')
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
