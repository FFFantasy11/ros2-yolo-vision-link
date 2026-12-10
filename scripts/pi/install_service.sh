#!/bin/bash
# ============================================================================
# 安装树莓派开机自启（用户级 systemd 服务 + linger）
#
# 装两个服务：
#   vision-cam.service  摄像头采集（V4L2 -> CompressedImage）
#   vision-imu.service  MPU6050 采集（I2C -> sensor_msgs/Imu）
#
# 为什么用用户级 systemd 而不是系统级 /etc/systemd/system：
#   系统级要 sudo（树莓派上要密码，没法脚本全自动），且单元里得再写一遍
#   User=/Group= 和设备权限；用户级配合 linger 同样能做到
#   「开机即起、不需登录」，且完全不动 /etc。
#
# 用法（在树莓派上）：bash ~/vision_project/scripts/pi/install_service.sh
# 卸载：  systemctl --user disable --now vision-cam vision-imu
#         rm ~/.config/systemd/user/vision-{cam,imu}.service
# ============================================================================
set -euo pipefail

# 定位项目根（本脚本在 scripts/pi/ 下，往上两级）
HERE="$(cd "$(dirname "$0")" && pwd)"
PROJ="$(cd "$HERE/../.." && pwd)"

# 用户级服务单元放在家目录下，不需要任何权限
UNIT_DIR="$HOME/.config/systemd/user"

echo "项目目录: $PROJ"

# ---- 前置检查：没编译过就别装服务，否则服务会一直重启失败 ----------------
if [ ! -x "$PROJ/ros2_ws/install/vision_cam/lib/vision_cam/cam_node" ]; then
    echo "❌ 找不到已编译的 cam_node，请先执行："
    echo "   cd $PROJ/ros2_ws && source /opt/ros/jazzy/setup.bash && colcon build --packages-select vision_cam"
    exit 1
fi

# vision_imu 是可选的：只接了摄像头、没接 IMU 时，跳过 IMU 服务即可，
# 不该因为这个挡住摄像头服务。
HAVE_IMU=0
if [ -x "$PROJ/ros2_ws/install/vision_imu/lib/vision_imu/imu_node" ]; then
    HAVE_IMU=1
else
    echo "⚠️ 未找到已编译的 imu_node，本次跳过 IMU 服务"
    echo "   需要时先编译：colcon build --packages-select vision_imu"
fi

# wire.xml 是 DDS 绑定有线口的配置，服务单元里写死了引用它。
# 缺了的话 Fast DDS 会报「找不到 profile 文件」直接启动失败。
if [ ! -f "$PROJ/config/wire.xml" ]; then
    echo "❌ 缺少 $PROJ/config/wire.xml（应为 wire-pi.xml 的副本）"
    echo "   在 Windows 上跑 bash scripts/deploy.sh pi 会自动放好"
    exit 1
fi

mkdir -p "$UNIT_DIR"

# 用 sed 把模板里的 @HOME@ 替换成真实家目录。
# 分隔符用 | 而不是 /：家目录路径里含 /，用 / 会把 sed 语法搞乱。
sed "s|@HOME@|$HOME|g" "$HERE/vision-cam.service.in" > "$UNIT_DIR/vision-cam.service"

if [ "$HAVE_IMU" = "1" ]; then
    sed "s|@HOME@|$HOME|g" "$HERE/vision-imu.service.in" > "$UNIT_DIR/vision-imu.service"
fi

# 核心一步：linger 允许「用户未登录时也保持该用户的 systemd 实例运行」。
# 没有它，服务只在登录后才启动——上电不开机登录就收不到流。
# 不需要 sudo（对自己账号有权限），失败时给出可读的补救提示。
loginctl enable-linger "$USER" 2>/dev/null || echo "⚠️ enable-linger 失败，重启后需登录一次才会启动"

# 手动跑着的同名进程会和服务抢设备（摄像头是独占的），先停掉。
# "cam_no[d]e" 的方括号是自排除技巧：正则 [d] 匹配 d，
# 这条命令自己的命令行里写的是字面量 "[d]"，所以不会匹配到自己。
if pgrep -f "vision_cam/lib/vision_cam/cam_no[d]e" > /dev/null; then
    echo "停止手动启动的 cam_node …"
    pkill -f "vision_cam/lib/vision_cam/cam_no[d]e" || true
    sleep 1
fi

if [ "$HAVE_IMU" = "1" ] && pgrep -f "vision_imu/lib/vision_imu/imu_nod[e]" > /dev/null; then
    echo "停止手动启动的 imu_node …"
    pkill -f "vision_imu/lib/vision_imu/imu_nod[e]" || true
    sleep 1
fi

# daemon-reload：让 systemd 重新读刚写进去的单元文件（不 reload 会用旧内容）
systemctl --user daemon-reload
# enable：登记开机自启（创建 .wants 符号链接），但**不**立刻启动
systemctl --user enable vision-cam.service
# restart：立刻启动。用 restart 而不是 start，是为了覆盖「已在跑」的情况
systemctl --user restart vision-cam.service

if [ "$HAVE_IMU" = "1" ]; then
    systemctl --user enable vision-imu.service
    systemctl --user restart vision-imu.service
fi

# 等 3 秒让摄像头 open 完成、IMU 零偏校准跑完，再看状态才有意义
sleep 3

echo "--- 服务状态 ---"
systemctl --user --no-pager status vision-cam.service | head -8
if [ "$HAVE_IMU" = "1" ]; then
    echo
    systemctl --user --no-pager status vision-imu.service | head -8
fi
echo
echo "查看日志： journalctl --user -u vision-cam -f  /  -u vision-imu -f"
echo "停止服务： systemctl --user stop vision-cam vision-imu"
