#!/bin/bash
# ============================================================================
# 手动启动采集节点（前台运行，Ctrl-C 停止）——调试用
#
# 日常开机自启走 systemd：systemctl --user start vision-cam
# 两者不能同时跑：摄像头是独占设备，第二个进程会报
#   [ERROR] ... VIDIOC_STREAMON: Device or resource busy
#
# 用法：
#   bash scripts/pi/start_cam.sh
#   bash scripts/pi/start_cam.sh --ros-args -p exposure:=200    # 暗环境调亮
#   bash scripts/pi/start_cam.sh --ros-args -p quality:=60      # 临时降画质省带宽
#
# 命令行里 -p 给的参数优先级高于 yaml 文件，改完重启就恢复，适合临时试验。
# ============================================================================

# 不能用 set -u：ROS 的 setup.bash 会引用未定义变量，一开 -u 就静默退出
set -o pipefail

PROJ="${VISION_PROJECT:-$HOME/vision_project}"

# 顺序不能反：先底层工作空间，再本工作空间（后者会覆盖同名环境变量）
source /opt/ros/jazzy/setup.bash
source "$PROJ/ros2_ws/install/setup.bash"

# DDS 绑定到有线口；没有这个文件（比如纯 WiFi 运行）就不设，走默认传输
[ -f "$PROJ/config/wire.xml" ] && export FASTRTPS_DEFAULT_PROFILES_FILE="$PROJ/config/wire.xml"

# 启动前先确认自启服务没在跑，否则会撞「设备忙」，报错很难看懂
if systemctl --user is-active --quiet vision-cam 2>/dev/null; then
    echo "⚠️ 开机自启服务 vision-cam 正在运行，会抢摄像头。先执行："
    echo "   systemctl --user stop vision-cam"
    exit 1
fi

# exec：用 cam_node 替换当前 shell 进程。
# 好处是 Ctrl-C 的信号直接送达节点本身，不用「bash 收信号 -> 转发给子进程」，
# 停止更干净（ps 列表里也不会多一层 bash）。
# "$@" 把用户额外传的参数（如 --ros-args -p exposure:=200）原样追加到后面。
exec "$PROJ/ros2_ws/install/vision_cam/lib/vision_cam/cam_node" \
    --ros-args \
    --params-file "$PROJ/ros2_ws/install/vision_cam/share/vision_cam/config/cam.yaml" \
    "$@"
