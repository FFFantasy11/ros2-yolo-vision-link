<div align="center">

# 树莓派 5 × ROS 2 × YOLOv8 实时视觉链路

**USB 摄像头 + I2C 陀螺仪 → 树莓派采集 → 千兆 DDS → 主机推理与融合 → 浏览器显示**

采集到出包 28.7 ms ｜ 图像 20 fps + IMU 100 Hz ｜ 零队列积压 ｜ 浏览器零插件

[![License](https://img.shields.io/badge/license-MIT-blue.svg)](LICENSE)
![ROS 2](https://img.shields.io/badge/ROS_2-Jazzy-22314E)
![Ubuntu](https://img.shields.io/badge/Ubuntu-24.04-E95420)
![Platform](https://img.shields.io/badge/platform-Raspberry_Pi_5_%2B_x86__64-brightgreen)
![C++](https://img.shields.io/badge/C%2B%2B-17-00599C)
![Python](https://img.shields.io/badge/Python-3.12-3776AB)

[快速开始](#快速开始) · [架构](#架构) · [性能实测](#性能实测) · [排障](#排障) · [零基础图解](docs/项目全景解读.html) · [代码导览](docs/代码导览.md)

</div>

> **分支说明：当前是 `pi-single-board`（树莓派单板模式）**
> 采集、YOLO 推理、Madgwick 融合与网页服务全部跑在树莓派 5 本机，不再需要主机。
> 下文和 `docs/` 中的主机架构说明与性能数据保留自 `main` 分支，仅作对照，**不代表本分支**；
> 单板模式的部署步骤、实测数据与已知限制见 [docs/树莓派单板部署.md](docs/树莓派单板部署.md)；
> 逐层原理（USB/UVC、I2C/MPU6050、Madgwick、DDS/QoS、打包协议、线程与前端渲染）见 [docs/底层原理详解.md](docs/底层原理详解.md)。

![系统全景](docs/images/system-overview.svg)

## 这是什么

一台树莓派接 USB 摄像头放在房间那头，一台上位机放在桌上跑 YOLOv8，
任何有浏览器的设备都能实时看到画面和检测框。

和"装个监控 App"的区别在于：画面里的东西是**被认出来的**。
框的位置、类别、置信度都在浏览器里实时画出来，端到端延迟压到了 24 ms 以内。

| 指标 | 实测值 |
|---|---|
| 视频流 | 640×480 @ 20 fps，YUYV 直采，JPEG 质量 80 |
| 姿态流 | MPU6050 @ 100 Hz，频率抖动 0.30 ms；主机端融合成四元数 |
| 网络带宽 | 约 6.2 Mbps（图像每帧约 38 KB，IMU 可忽略） |
| 链路延迟 | 网线直连 RTT p50 **0.16 ms**，max 0.21 ms，0 丢包 |
| 推理耗时 | YOLOv8n，CPU 8 线程，p50 18.4 ms / p95 24.1 ms |
| 采集 → 出包 | p50 **28.7 ms**，p95 34.3 ms（浏览器上屏再加 5~8 ms） |
| 树莓派占用 | 采集 0.17 核 / 22.9 MB 常驻；IMU 另占 1.5% 核 |

![实时检测画面](docs/images/screenshot.jpg)

*浏览器里的实际画面：顶部依次是渲染帧率、推理耗时、端到端延迟、当前目标数；
框与标签由前端 canvas 绘制，图像本身不经二次编码。截图为公开演示做过整体虚化。*

![动态演示](docs/images/demo.gif)

*动态演示（截取开头 7 秒；完整录屏 27 秒 / 5 MB，[点此下载](https://raw.githubusercontent.com/FFFantasy11/ros2-yolo-vision-link/main/docs/videos/demo.mp4)）：
检测框实时跟随物体，右侧立方体随板子转动，顶部指标同步刷新。*

视频只有一路 640×480 / 20 fps，看静态图判断不出「到底跟不跟手」，
所以把延迟和抖动的判断留给这段录屏：画面、框、立方体是同一帧出的，
三者对不上就说明汇合点出了问题。

## 架构

四个 ROS 2 节点：**采集两个**（`vision_cam` / `vision_imu`，都在树莓派）、
**主机两个**（`vision_detect` / `vision_probe`）。节点之间只靠话题交接，彼此不需要认识对方：

![节点协作](docs/images/node-graph.svg)

| 节点 | 所在机器 | 语言 | 职责 |
|---|---|---|---|
| `vision_cam` | 树莓派 5 | **C++** | V4L2 取流 → JPEG → 发布 `/image_raw/compressed`。`VIDIOC_S_CTRL` 直写曝光/增益 |
| `vision_detect` | 主机 | **Python** | 订阅话题 → YOLOv8 推理 → 内置 HTTP + WebSocket 推流，兼网页服务器 |
| `vision_probe` | 主机 | **C++** | 只订阅不推理，测帧率/带宽/帧间隔分位/延迟，排障用 |
| `vision_imu` | 树莓派 5 | **C++** | I2C 读 MPU6050 原始六轴 → 发布 `/imu/data_raw`；姿态在主机端融合 |

> 图中两条链路互不依赖：视频走 USB、IMU 走 I2C，各有自己的节点与话题，各自开机自启。
> **唯一的汇合点是 `vision_detect`** —— 它把姿态塞进每一帧的 header，所以画面和立方体
> 天然同一时刻。任一设备掉线只影响自己那一路，这也是排查时先看「哪条流断了」的原因。

**为什么推理是 Python**：OpenCV 4.6 的 DNN 模块加载 YOLOv8 会在检测头 `Add` 节点
断言失败，onnxsim 融合后 `forward()` 又报形状错误；onnxruntime 的 C++ 头文件拿不到。
ultralytics/torch 这条栈没法在 C++ 里等价替换。采集与探针没有这个约束，所以用 C++，
在 Pi 上省掉解释器和 numpy 中转。完整取舍见 [`docs/设计说明.md`](docs/设计说明.md)。

**为什么不会积压**：话题 QoS 固定 `BEST_EFFORT + KEEP_LAST(1)`。
旧的 `usb_cam`（`RELIABLE + KEEP_LAST(100)`）在 20 fps 下会堆出 61 MB 队列，
实测延迟 956 ms 且越跑越长；只留最新一帧后降到亚毫秒。

## 目录结构

```
vision_project/
├── ros2_ws/                      ROS 2 工作空间（节点源码唯一出处）
│   └── src/
│       ├── vision_cam/           [C++ / ament_cmake] 树莓派采集节点
│       ├── vision_detect/        [Python / ament_python] 推理 + 网页服务（含 web/index.html）
│       ├── vision_probe/         [C++ / ament_cmake] 链路探针
│       └── vision_imu/           [C++ / ament_cmake] 树莓派 MPU6050 采集（可选）
├── scripts/
│   ├── deploy.sh                 一条命令同步 + 编译到两台机器
│   ├── backup.sh                 生成可恢复的备份快照
│   ├── pi/                       systemd 单元、安装自启、启停、摄像头自检
│   ├── host/                     启动/停止/状态、桌面快捷方式、下载权重
│   ├── setup/                    环境自检（主机 / 树莓派）、按 MAC 找主机 IP
│   └── tests/                    ws_check.py 协议自检；ws_stats.py 逐帧耗时统计
├── config/
│   ├── wire-host.xml / wire-pi.xml   Fast DDS 配置（各自有线口白名单）
│   └── chrony-host.conf / -pi.conf   两机时间同步片段
├── docs/
│   ├── 项目全景解读.html          零基础图解：数据流、节点协作、设计取舍
│   ├── 代码导览.md               ★ 每个文件干什么、按什么顺序读、改东西改哪
│   ├── 设计说明.md               架构、语言选型、每条取舍的实测依据
│   ├── 验收记录.md               实测数据与复现命令
│   ├── 性能量化表.md             逐帧耗时拆解、抖动来源与优化排序
│   ├── 环境配置清单.md           系统 / ROS / 依赖 / 环境变量 / 启动命令
│   ├── images/                   README 用的架构图、网页截图与演示 GIF
│   ├── videos/                   完整演示录屏（README 提供下载链接）
│   └── history/                  早期方案的决策留存
└── legacy_python/                最初的 Python 实现（仅作对照，不参与运行）
```

## 快速开始

### 0. 硬件

- 树莓派 5（4 GB 起）+ 官方 27W 电源（普通 5V/3A 会把 USB 口限流到 600 mA，画面会掉帧）
- UVC 免驱 USB 摄像头（`/dev/video0`）
- （可选）MPU6050 / GY-521 六轴模块，接 I2C-1 的 pin 3/5，见「IMU 姿态（可选）」
- 上位机：x86_64，8 核以上（推理是 CPU 跑的）
- 一根网线（可选但强烈推荐：直连后延迟从毫秒级抖动的 WiFi 变成亚毫秒）

### 1. 两端装依赖

两端都要：

```bash
sudo apt update
sudo apt install -y ros-jazzy-ros-base libopencv-dev python3-colcon-common-extensions
```

树莓派另加 `v4l-utils`；主机另建 venv 装推理栈：

```bash
# 主机：venv 必须带 --system-site-packages，否则找不到 rclpy
python3 -m venv --system-site-packages ~/venv

# torch 单独装 CPU 版，否则会拉 2 GB 的 CUDA 包
~/venv/bin/pip install torch==2.15.0+cpu torchvision==0.29.1+cpu \
    --index-url https://download.pytorch.org/whl/cpu

~/venv/bin/pip install -r ros2_ws/src/vision_detect/requirements.txt
```

> numpy 必须留在 1.x。cv2 4.10 与 torch 2.15 都是按 numpy 1.x 的 C-API 编译的，
> 升到 2.x 直接 import 失败。

### 2. 取代码与权重

```bash
git clone https://github.com/FFFantasy11/ros2-yolo-vision-link.git ~/vision_project
cd ~/vision_project

# 主机上：下载 YOLOv8n 权重到 ~/yolov8n.pt（仓库不放二进制）
bash scripts/host/fetch_model.sh
```

### 3. 编译

```bash
cd ros2_ws
source /opt/ros/jazzy/setup.bash

# 树莓派
colcon build --packages-select vision_cam vision_imu --cmake-args -DCMAKE_BUILD_TYPE=Release

# 主机
colcon build --packages-select vision_detect vision_probe --symlink-install
```

### 4. 联网（可选）

不插网线也能跑，走 WiFi 即可，只是帧间隔的 p99 会从 52 ms 抖到 210 ms。

想走有线直连就配一段静态网段（`192.168.10.0/24`，两边都不设网关）：

| 机器 | 接口 | 地址 |
|---|---|---|
| 主机 | 有线口 | `192.168.10.1/24` |
| 树莓派 | `eth0` | `192.168.10.2/24` |

然后把 DDS 绑定到有线口——两端内容只差白名单里那个地址：

```bash
cp config/wire-host.xml config/wire.xml    # 主机
cp config/wire-pi.xml   config/wire.xml    # 树莓派
```

`config/wire.xml` 存在时脚本会自动启用它；不存在就走默认传输，不会报错。

### 5. 启动

**树莓派**（前台运行，`Ctrl-C` 停）：

```bash
bash scripts/pi/start_cam.sh
```

**主机**（后台起服务并自动打开浏览器）：

```bash
bash scripts/host/start_detect.sh
```

然后在任意设备的浏览器里打开 `http://<主机地址>:8000`。

启动顺序建议树莓派在前，反了也能起，只是主机会先空转等帧。

## 常用命令

| 操作 | 树莓派 | 主机 |
|---|---|---|
| 启动 | `bash scripts/pi/start_cam.sh` | `bash scripts/host/start_detect.sh` |
| 停止 | `Ctrl-C` 或 `systemctl --user stop vision-cam` | `bash scripts/host/stop_detect.sh` |
| 状态 | `bash scripts/pi/cam_ctl.sh status` | `bash scripts/host/status.sh` |
| 日志 | `journalctl --user -u vision-cam -f` | `tail -f /tmp/vision-detect.log` |
| 环境自检 | `bash scripts/setup/verify_env.sh --pi` | `bash scripts/setup/verify_env.sh` |
| 链路测速 | — | `ros2 run vision_probe probe_node -p seconds:=15.0` |
| 姿态融合 | — | `bash scripts/host/start_imu_fusion.sh start / stop / status` |

### 从开发机一键部署到两台机器

```bash
# 先在 ~/.ssh/config 里配好两个别名，或直接用 user@ip
PI_HOST=pi@192.168.10.2 HOST_HOST=me@192.168.1.20 \
    bash scripts/deploy.sh all --build
```

不带 `--build` 则只同步不编译。

## 开机自启与桌面快捷方式

**树莓派**——用户级 systemd + linger，上电即出流，不需要登录、不用 sudo：

```bash
bash scripts/pi/install_service.sh
```

这一条会同时装两个服务，都登记开机自启：

| 服务 | 管什么 | 重启策略 |
|---|---|---|
| `vision-cam` | 摄像头采集 | `always` / 3 s，60 s 内最多 5 次 |
| `vision-imu` | MPU6050 采集 | `always` / 10 s，300 s 内最多 3 次 |

两者都用 `ConditionPathExists` 做启动前置判断，条件不满足时 systemd 直接跳过、
**不计重启次数**，所以不会出现「没插设备却反复拉起」的空转。

`vision-imu` 额外做一步：启动前读 `WHO_AM_I`（寄存器 `0x75`）确认模块真的应答，
最多等 60 秒。这样开机时「I2C 驱动先加载、模块后上电」的先后顺序不会导致启动失败。

日志一律走 journald：

```bash
journalctl --user -u vision-cam -f
journalctl --user -u vision-imu  -f
```

> 限流参数 `StartLimitIntervalSec` / `StartLimitBurst` 必须写在 **`[Unit]` 段**。
> 写在 `[Service]` 段会被 systemd 静默忽略，日志里只留一行
> `Unknown key name ... ignoring`，实际退化成默认的 10 秒窗口。这个坑踩过一次。

**主机**——在桌面生成"启动 / 停止"两个双击图标：

```bash
bash scripts/host/install_shortcut.sh
```

> 图标双击没反应，多半是缺桌面图标扩展：
> `sudo apt install gnome-shell-extension-desktop-icons-ng`

## 配置

改 YAML 后重启节点即可，不用重编译。

`ros2_ws/src/vision_cam/config/cam.yaml`

| 参数 | 默认 | 说明 |
|---|---|---|
| `device` | `/dev/video0` | 摄像头设备节点 |
| `width` / `height` / `fps` | 640 / 480 / 20.0 | 分辨率与目标帧率 |
| `fourcc` | `YUYV` | 部分模组 MJPG 上限只有 10 fps |
| `quality` | 80 | JPEG 质量，带宽紧张就降到 70 |
| `buffers` | 4 | 必须 > 1，设 1 会让帧率减半 |
| `exposure` | 100 | 单位 100 µs（100 = 10 ms），暗环境调到 200~300 |
| `gain` / `brightness` | 63 / 0 | 固定值，避免自动曝光来回跳 |

`ros2_ws/src/vision_detect/config/detect.yaml`

| 参数 | 默认 | 说明 |
|---|---|---|
| `model` | `~/yolov8n.pt` | 权重路径，支持 `~` 展开 |
| `imgsz` | 640 | 推理输入尺寸 |
| `conf` / `iou` | 0.4 / 0.7 | 置信度与 NMS 阈值 |
| `classes` | `[]` | 空 = 80 类全检；只检人写 `[0]` |
| `threads` | 8 | torch 线程数，按物理核给 |
| `port` / `bind` | 8000 / `0.0.0.0` | 网页服务监听地址 |
| `use_imu` | `true` | 网页 3D 视图用的姿态订阅开关，关掉就不再建订阅 |
| `imu_topic` | `/imu/data` | 姿态来源，必须是融合后的话题（原始话题没有四元数） |

环境变量（都可选）：

| 变量 | 默认 | 用途 |
|---|---|---|
| `PI_HOST` / `HOST_HOST` | `pi` / `host` | `deploy.sh`、`backup.sh` 使用的 ssh 目标 |
| `VISION_PYTHON` | `~/venv/bin/python3` | 带 torch 的解释器路径 |
| `VISION_PROJECT` | `~/vision_project` | 项目根目录（脚本默认值） |

## IMU 姿态（可选）

给整条视觉链路补一个"身体感"：MPU6050 接在树莓派的 I2C-1 上，与摄像头
**物理上完全独立**（一个走 USB、一个走 I2C），两路可以同时跑。

采到的是六轴原始数据（加速度 + 角速度，100 Hz），融合成姿态后推到网页上，
就成了右侧那个跟着硬件一起转的 3D 立方体。**注意能力边界**：roll / pitch 有重力当
绝对参考，可信；yaw 没有磁力计就只能靠陀螺积分，必然漂——这条后面单独说。

### 接线

| GY-521 | 树莓派 40 针 | 说明 |
|---|---|---|
| VCC | pin 1（3.3 V） | 模块带 LDO 也能接 5 V，但 3.3 V 与 GPIO 电平一致最稳 |
| GND | pin 6 | |
| SDA | pin 3（GPIO2/SDA1） | |
| SCL | pin 5（GPIO3/SCL1） | |

上拉电阻不用外加：GY-521 板载 4.7 kΩ 与 Pi 板载 1.8 kΩ 并联约 1.3 kΩ，400 kHz 可用。
`AD0` 接地 = 地址 `0x68`（默认就是它），接 3.3 V 则变成 `0x69`。
`INT` 不接——第一版靠定时轮询，不用数据就绪中断。

### 先验硬件，再谈软件

```bash
# 1. 设备在不在（应出现 0x68）
i2cdetect -y 1

# 2. 读 WHO_AM_I，应为 0x68（兼容片可能是 0x72 / 0x98）
i2cget -y 1 0x68 0x75
```

两条都正常再往下。若报 `Permission denied`，把用户加进 `i2c` 组——
`i2c-tools` 的 udev 规则会把 `/dev/i2c-1` 的所属组设成 `i2c` 而不是 `dialout`。

### 启动

```bash
# 树莓派：采原始数据（启动时需静止约 2 秒做零偏校准）
ros2 run vision_imu imu_node --ros-args \
  --params-file ros2_ws/install/vision_imu/share/vision_imu/config/imu.yaml

# 主机：融合成姿态
bash scripts/host/start_imu_fusion.sh        # start | stop | status | restart
```

| 话题 | 谁发 | 内容 |
|---|---|---|
| `/imu/data_raw` | `vision_imu`（Pi） | 原始加速度/角速度；`orientation_covariance[0] = -1` 表示无姿态估计 |
| `/imu/data` | `imu_filter_madgwick`（主机） | 融合后的四元数 |

这两个名字不是随便起的：madgwick 2.x 把输入写死成 `imu/data_raw`、输出写死成 `imu/data`，
没有 `imu_topic` 参数可改，所以 Pi 端必须发 `data_raw` 才能直接对接。

### 数据怎么走

```
MPU6050 ─I2C 400k─► imu_node ──DDS──► imu_filter_madgwick ──► detect_node ──WS──► 浏览器
         100 Hz              100 Hz          100 Hz            随帧 20 Hz        60 fps
         (Pi 上采)            (Pi 发)          (主机融合)         (主机推)        (插值上屏)
```

| 环节 | 频率 | 说明 |
|---|---|---|
| I2C 采样 | 100 Hz | 一次读 14 字节（加速度 6 + 温度 2 + 角速度 6），约 0.4 ms，占空比 4% |
| `/imu/data_raw` | 100 Hz | 和图像同一套 QoS（`BEST_EFFORT + KEEP_LAST(1)`）：宁可丢一帧也不积压 |
| `/imu/data` | 100 Hz | 主机端融合出四元数，`orientation` 已填好（`/imu/data_raw` 里这一位是空的） |
| WebSocket | 20 Hz / 30 Hz | 图像在走时姿态塞进帧 header 一起发；图像停了切成 30 Hz 纯文本帧 |

**为什么融合放在主机、Pi 上只采原始数据**：Pi 那边只做最贴近硬件的事——读寄存器、
打时间戳、发出去，进程越少越好；一旦姿态不对，只要看 `/imu/data_raw` 是否正常，
就能分清是"采集坏了"还是"融合坏了"。融合用的是现成的 `imu_filter_madgwick`，
装在主机上跟在 Pi 上效果一样，没必要往板子上多塞一个进程。

### 三条命令验证链路

```bash
ros2 topic hz /imu/data_raw                  # 应为 100 Hz，周期标准差 < 1 ms（实测 0.30 ms）
ros2 topic echo /imu/data --once | head -8   # 四元数四个分量都不为 0、模长≈1
curl -s <主机IP>:8000/health                 # imu 计数在涨 = 姿态已经走到网页这一层
```

依次不通就依次排查：Pi 的 `i2cget` → 话题在不在 → 融合节点在不在 → 网页这一层。
这样分段，比在网页上盯着立方体猜要快得多。

### 参数

`ros2_ws/src/vision_imu/config/imu.yaml`

| 参数 | 默认 | 说明 |
|---|---|---|
| `device` / `address` | `/dev/i2c-1` / 104 | `104` 即 `0x68`；yaml 用十进制避免解析歧义 |
| `rate_hz` | 100.0 | I2C 读 14 字节约 0.4 ms，占空比 4% |
| `gyro_range_dps` | 500 | 65.5 LSB/(°/s)，手晃和转向都够 |
| `accel_range_g` | 2 | 16384 LSB/g，四档里最灵敏 |
| `dlpf` | 3 | 44 Hz 硬件低通，压在 Nyquist(50 Hz) 以下 |
| `calibrate` / `calib_samples` | true / 200 | 静止 2 秒取陀螺零偏 |
| `topic` | `/imu/data_raw` | 必须与 madgwick 的输入约定一致 |

### 两个必须知道的坑

**1. 多个 madgwick 实例会让姿态"乱跳"。** 两个实例同时发布 `/imu/data`，
订阅方交替收到两套姿态，现象很像"滤波发散了"，实际是两个数据源。
`start_imu_fusion.sh` 在 `start` 和 `stop` 里都做了兜底清理，别绕过脚本手工 `ros2 run`。

**2. 必须设 `constant_dt`。** madgwick 默认拿消息头时间差当积分步长。
实测上游只要出现一次 276 ms 的调度空档，单步积分就把姿态翻过去（输出变成 178° 的错误值），
之后再也收敛不回来。脚本固定 `constant_dt:=0.01`：丢帧只让时间轴慢一点，姿态不会崩。

### MPU6050 的能力边界

六轴、没有磁力计：

| 量 | 能力 |
|---|---|
| roll / pitch | 有重力当绝对参考，长期稳定，误差约 ±1~2° |
| yaw | 无绝对参考，靠陀螺积分，**必然漂移**（校零后典型 1~5°/分钟） |

要绝对航向就得加磁力计、换 9 轴（ICM20948 / BNO055），或者做视觉惯性融合——
后者还要解决相机与 IMU 的时间同步和外参标定，是另一个量级的工作。

### 与摄像头共存

两者不抢硬件（USB vs I2C），CPU 也远不到瓶颈：`cam_node` 约 0.3 核、`imu_node` 不到 0.05 核，
而 Pi 5 有四核。真正要盯的是**调度抖动**——JPEG 编码是 CPU 密集型的大块操作，
若与 IMU 定时器落在同一核上，采样周期会出现几十毫秒的抖动。

```bash
ros2 topic hz /imu/data_raw      # Jazzy 的 hz 默认按 sensor data QoS 订阅，直接可用
```

周期标准差超过 1 ms，就给两个服务绑不同核（systemd 的 `CPUAffinity=`）。

### 网页上的 3D 姿态

浏览器打开 `http://<主机IP>:8000`，右侧就是「姿态 · 3D」面板：

![网页上的 3D 姿态](docs/images/screenshot-imu.jpg)

*浏览器里的实际页面：左边是 YOLO 实时画面（为公开演示做过整体虚化，检测框与标签
仍是前端 canvas 画的矢量元素），右边立方体跟着 MPU6050 转，下面三格是
`ROLL / PITCH / YAW`。这张图是在按过「置零」之后截的，所以立方体正立、角度接近 0°。*

```
/imu/data ──► detect_node ──► WebSocket ──► canvas 2D 手绘的透视投影
 (四元数)      (转成欧拉角)      随图像同帧      立方体 + 地面网格 + 世界轴
```

面板上每一块都有用处，不是装饰：

| 元素 | 看它干什么 |
|---|---|
| 半透明立方体 | 直接读安装姿态：哪条棱朝天、往哪边翻多少 |
| 地面网格 | 给"水平面"一个参照。没有网格时，单看立方体分不清是它转了还是本来就斜的 |
| X / Y / Z 轴 | ENU 世界系穿过立方体中心：红=东、绿=北、蓝=天 |
| `ROLL / PITCH / YAW` | 同一姿态的欧拉角读数，便于报数和记录 |
| 「置零」 | 把**当前**姿态定义为 0°，应对倒装 / 斜放；只改显示，不改数据 |
| 「复位」 | 丢掉零位，回到 ENU 绝对姿态 |
| 右上角胶囊 | `IMU 在线` / `IMU 离线`；800 ms 收不到姿态就算离线 |

几个设计点，看代码前先知道这几条会省很多时间：

- **姿态和图像挤在同一条消息里。** `imu` 字段放在帧的 header 中，所以画面和姿态
  天然同一时刻；如果各走一条通道，网络一抖动就会"立方体比画面快半拍"，很容易
  误判成滤波有问题。
- **相机没出图时另有一条纯文本帧**（`{"imu": {...}}`，约 30Hz）。
  图像正常时不发，断流 0.5 秒后才接管，这样"画面坏了"和"IMU 坏了"能分开诊断。
- **前端不依赖任何 CDN。** 整个项目是离线环境，为画一个方块引 three.js 不划算；
  立方体的投影是自己算的（四元数 → 旋转矩阵 → 相机基向量 → 透视除法），
  顺带能画出地平网格和穿过立方体的世界轴。
- **100 Hz 的姿态不会直接画到 60 fps 的屏幕上。** 姿态随帧进来只有 20 Hz，直接画会
  一格一格跳；所以前端对四元数做 `slerp`，时间常数 50 ms——既平滑，又不会明显滞后
  （滞后太多的话，晃板子时立方体会像泡在水里）。
- **"置零"乘的是 `qZero⁻¹ ⊗ qNow`**，顺序反了会越置零越歪。这条和四元数顺序
  （`[x,y,z,w]`，不是 three.js 的 wxyz）一起写在 `docs/代码导览.md` 里了。

世界坐标系是 ENU（东-北-天，`world_frame:=enu`）：立方体 z 轴朝天，平放时正立。
yaw 无绝对参考，会漂——这是六轴的固有限制，不是页面算错。

## 性能实测

同一套硬件、同一段画面，C++ 采集节点替换 Python 版后的对比：

| 指标 | Python 版 | 本仓库 |
|---|---|---|
| 出流帧率 | 19.9 fps | **20.0 fps** |
| 帧间隔 p95 | 54.5 ms | **52.2 ms** |
| 链路 RTT p50 | 3.6 ms | **0.16 ms** |
| 树莓派常驻内存 | ~120 MB | **22.9 MB** |
| 树莓派启动耗时 | ~1.5 s | **< 0.2 s** |

> 早期版本曾按短时抽样报过「端到端 18~24 ms」。后来口径改成 60 秒逐帧统计（且已并入
> IMU 订阅与姿态打包），数值以 **28.7 ms** 为准；两套数口径不同，不能直接对比。

复现命令与逐项数据见 [`docs/验收记录.md`](docs/验收记录.md)。

### 逐帧耗时与抖动

| 指标 | p50 | p95 | p99 |
|---|---|---|---|
| 服务端单帧（采集 → 出包） | **28.7 ms** | 34.3 | 35.0 |
| 其中 YOLOv8n 推理 | 18.4 ms | 24.1 | 24.5 |
| 浏览器到达间隔（标称 50 ms） | 49.2 ms | 57.9 | 59.6 |

60 秒 1195 帧，**没有一次 >100 ms 的停顿**；主机 3.56 核、Pi 0.17 核、6.2 Mbps。

分阶段拆解（每毫秒花在哪）、为什么是这个数、是否达标的判定和优化方向见
[`docs/性能量化表.md`](docs/性能量化表.md)。

## 排障

| 现象 | 原因 | 处理 |
|---|---|---|
| 浏览器一片空白，`frames` 不涨 | 树莓派没出流 | `bash scripts/pi/cam_ctl.sh status`，看进程与 journal |
| `Device or resource busy` | 自启服务和手动脚本抢摄像头 | `systemctl --user stop vision-cam` 后再手动跑 |
| ping 得通但收不到帧 | 两端 `wire.xml` 用反了或白名单填错 | 主机填 `.1`、Pi 填 `.2`，别混用 |
| 帧间隔 p99 突然变 210 ms | 没插网线却还设了 `FASTRTPS_DEFAULT_PROFILES_FILE` | 删掉 `config/wire.xml` 或取消该环境变量 |
| `ros2 run` 起不来检测节点 | 系统 python 没有 torch | 用 `scripts/host/start_detect.sh`，或设 `VISION_PYTHON` |
| 双击桌面图标毫无反应 | 脚本加了 `set -u`，ROS 的 `setup.bash` 引用未定义变量后静默退出 | 保持 `set -o pipefail`，不要加 `-u` |
| 串口命令把 SSH 会话自己杀了 | `pkill -f "xxx.py"` 匹配到了自己的命令行 | 用 pidfile，或 `pkill -f "xxx[.]py"` |
| 帧率只有 10 fps | 用了 MJPG，或 `buffers=1`，或自动曝光在来回调 | `fourcc: YUYV`、`buffers: 4`、`lock_controls: true` |
| import cv2 / torch 失败 | numpy 被升到 2.x | `pip install "numpy==1.26.4" --force-reinstall` |
| `i2cdetect -y 1` 报 Permission denied | `i2c-tools` 的 udev 规则把设备组设成 `i2c` | `sudo usermod -aG i2c $USER`，重新登录 |
| `i2cdetect` 全空、`i2cget` 无应答 | 接线错、模块没供电、地址不对 | 查 SDA/SCL 是否接反、`AD0` 是否接地（`0x68`） |
| 姿态数值在跳而不是发散 | 同时跑了多个 `imu_filter_madgwick` 实例 | `start_imu_fusion.sh stop` 会清理全部实例 |
| IMU 一启动 yaw 就快速漂 | 没做零偏校准，或校准时机身在动 | 静止后重启节点，看日志里的 σ 是否小于阈值 |
| 网页右侧立方体是歪的/倒的 | 传感器本身没放平（这是真实姿态） | 摆正后按「置零」，或点「复位」回到 ENU 绝对姿态 |
| 立方体显示「IMU 离线」 | `madgwick` 没起，或 `/imu/data` 被 DDS 白名单过滤 | `bash scripts/host/start_imu_fusion.sh status`，再看 `curl <主机>:8000/health` 里 `imu` 是否在涨 |
| 有画面但没有立方体 | `use_imu: false`，或没重启节点（改了 yaml 不重编即可，但要重启） | 查启动日志里有没有「姿态来源 /imu/data」这一行 |
| 延迟读数偶尔是负数（-1~-5 ms） | 延迟用「主机收到时刻 − Pi 打的时间戳」算，两端时钟差几毫秒就会穿零 | 属正常抖动；需要绝对值准就把两端的 chrony 都配好（见 `config/chrony-*.conf`） |

## 文档

| 文档 | 内容 |
|---|---|
| [`docs/项目全景解读.html`](docs/项目全景解读.html) | 零基础图解，含动画流程图。**不了解这个项目时先读这份**（下载后用浏览器打开） |
| [`docs/代码导览.md`](docs/代码导览.md) | **要读代码时先读这份**：每个文件干什么、建议阅读顺序、改参数查哪张表 |
| [`docs/设计说明.md`](docs/设计说明.md) | 架构与每条技术取舍的实测依据 |
| [`docs/验收记录.md`](docs/验收记录.md) | 实测数据 + 复现命令 + 历史阶段结论 |
| [`docs/性能量化表.md`](docs/性能量化表.md) | 逐帧耗时拆解、抖动来源、达标判定、优化方向（想知道"为什么慢、往哪优化"看这份） |
| [`docs/环境配置清单.md`](docs/环境配置清单.md) | 系统 / ROS / 依赖版本 / 环境变量 / 网络 / 时间同步 |
| [`docs/history/`](docs/history/) | 早期方案的决策留存（为什么放弃 MJPG、HLS 等） |

## 已知限制

- **Windows 上只能看网页**，不能直接跑 DDS。Windows 与主机在同一 WiFi 网段时，
  它没有到 `192.168.10.0/24` 的路由，要访问 Pi 的有线口得用 `ssh -J` 跳板。
- **树莓派不跑推理**。Pi 5 跑 YOLOv8n 只有 5~8 fps，所以推理固定在主机。
- **只支持 UVC 免驱摄像头**，且同一时刻只能有一个进程占用设备。
- **单路视频流**。多摄像头需要改 topic 与端口，当前没有做多实例隔离。
- **IMU 是六轴，没有绝对航向**。roll / pitch 靠重力长期稳定，yaw 会漂（校零后约 1~5°/分钟），
  要绝对朝向得加磁力计换 9 轴，或做视觉惯性融合。
- **换更高分辨率/帧率前先算账**：分辨率只影响编解码，不影响推理（YOLO 会先缩放到 `imgsz=640`）。
  主机是单 worker 串行，按实测系数外推，640×480 的吞吐上限约 39 fps、1280×720 约 34 fps、
  1920×1080 约 27 fps。另外当前模组枚举在 USB 2.0（480 Mbps），1080p YUYV 需要 124 MB/s，
  物理上传不过来 —— 升到 1080p 只能走 MJPG 直出。逐档推算与规避手段见
  [`docs/性能量化表.md`](docs/性能量化表.md)。
- 前端用 canvas 画原图 + 矢量框，没有做 H.264 硬编解码，带宽换的是零插件与零延迟。

## License

[MIT](LICENSE)

---

<details>
<summary><b>English</b></summary>

A real-time vision + attitude pipeline for Raspberry Pi 5 + ROS 2 Jazzy + YOLOv8.

A Pi 5 captures 640×480@20fps from a UVC camera over V4L2, compresses each frame to
JPEG and publishes it as `sensor_msgs/CompressedImage` with `BEST_EFFORT + KEEP_LAST(1)`
(so the queue can never build up). The same Pi reads an MPU6050 over I2C at 100 Hz and
publishes raw measurements on `/imu/data_raw`. A host machine subscribes over a direct
1 GbE link, runs YOLOv8n inference (~18 ms/frame on CPU), fuses the gyro/accel into a
quaternion with `imu_filter_madgwick`, and pushes the original frame plus vector bounding
boxes **and the current attitude in the same message header** to any browser over a small
WebSocket protocol (`[4B length][JSON header][JPEG]`). Capture-to-send latency is 28.7 ms
at 20 fps, while the 3D cube on the page follows the IMU smoothly via quaternion slerp.

Four nodes: `vision_cam` (C++, capture), `vision_imu` (C++, I2C),
`vision_detect` (Python, inference + fusion output + web), `vision_probe` (C++, link
diagnostics). Inference stays in Python because OpenCV 4.6's DNN module cannot load
YOLOv8 and ONNX Runtime C++ headers were not obtainable.

```bash
colcon build --packages-select vision_cam                     # on the Pi
colcon build --packages-select vision_detect vision_probe     # on the host
bash scripts/host/fetch_model.sh                              # download yolov8n.pt
bash scripts/host/start_detect.sh                             # serve on :8000
bash scripts/host/start_imu_fusion.sh start                   # attitude on /imu/data
```

</details>
