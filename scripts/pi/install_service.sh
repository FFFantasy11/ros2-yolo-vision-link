#!/bin/bash
# ============================================================================
# 树莓派单板模式：安装 4 个开机自启的用户级 systemd 服务
#
#   vision-cam.service       摄像头采集（V4L2 -> /image_raw/compressed）
#   vision-imu.service       MPU6050 采集（I2C -> /imu/data_raw）
#   vision-madgwick.service  姿态融合（/imu/data_raw -> /imu/data）
#   vision-detect.service    YOLO 推理 + 网页推流（HTTP/WS :8000）
#
# 与 main 分支（主机推理架构）的区别：
#   主机架构下 madgwick 与 detect 跑在主机上，这里全部搬到了树莓派本机；
#   服务模板里也不再绑定有线口 DDS 白名单（单板通信走本机，不依赖网线）。
#
# 为什么用用户级 systemd 而不是系统级 /etc/systemd/system：
#   系统级要 sudo（树莓派上要密码，没法脚本全自动），且单元里得再写一遍
#   User=/Group= 和设备权限；用户级配合 linger 同样能做到
#   「开机即起、不需登录」，且完全不动 /etc。
#
# 用法（在树莓派上）：bash ~/vision_project/scripts/pi/install_service.sh
# 卸载：  systemctl --user disable --now vision-cam vision-imu vision-madgwick vision-detect
#         rm ~/.config/systemd/user/vision-{cam,imu,madgwick,detect}.service
# ============================================================================
set -euo pipefail

# 定位项目根（本脚本在 scripts/pi/ 下，往上两级）
HERE="$(cd "$(dirname "$0")" && pwd)"
PROJ="$(cd "$HERE/../.." && pwd)"
WS="$PROJ/ros2_ws"

# 用户级服务单元放在家目录下，不需要任何权限
UNIT_DIR="$HOME/.config/systemd/user"

echo "项目目录: $PROJ"

# ---- 前置检查：没编译过就别装服务，否则服务会一直重启失败 ----------------
if [ ! -x "$WS/install/vision_cam/lib/vision_cam/cam_node" ]; then
    echo "❌ 找不到已编译的 cam_node，请先执行："
    echo "   cd $WS && source /opt/ros/jazzy/setup.bash && colcon build --packages-select vision_cam"
    exit 1
fi

if [ ! -x "$WS/install/vision_detect/lib/vision_detect/detect_node" ]; then
    echo "❌ 找不到已安装的 detect_node，请先执行："
    echo "   cd $WS && source /opt/ros/jazzy/setup.bash && colcon build --packages-select vision_detect"
    exit 1
fi

# 推理节点依赖 venv 里的 torch/ultralytics，系统 Python 里没有
if [ ! -x "$HOME/venv/bin/python3" ]; then
    echo "❌ 找不到 $HOME/venv/bin/python3"
    echo "   单板模式下推理跑在树莓派上，需要先建 venv 装 requirements（见 docs/树莓派单板部署.md）"
    exit 1
fi

# madgwick 是 apt 包，不在本仓库里
if [ ! -x /opt/ros/jazzy/lib/imu_filter_madgwick/imu_filter_madgwick_node ]; then
    echo "❌ 找不到 imu_filter_madgwick_node，请先安装："
    echo "   sudo apt-get install -y ros-jazzy-imu-filter-madgwick"
    exit 1
fi

# vision_imu 是可选的：只接了摄像头、没接 IMU 时，跳过 IMU 与融合服务，
# 不该因为这个挡住摄像头和检测服务。
HAVE_IMU=0
if [ -x "$WS/install/vision_imu/lib/vision_imu/imu_node" ]; then
    HAVE_IMU=1
else
    echo "⚠️ 未找到已编译的 imu_node，本次跳过 IMU / madgwick 服务"
    echo "   需要时先编译：colcon build --packages-select vision_imu"
fi

mkdir -p "$UNIT_DIR"

# 用 sed 把模板里的 @HOME@ 替换成真实家目录。
# 分隔符用 | 而不是 /：家目录路径里含 /，用 / 会把 sed 语法搞乱。
sed "s|@HOME@|$HOME|g" "$HERE/vision-cam.service.in"    > "$UNIT_DIR/vision-cam.service"
sed "s|@HOME@|$HOME|g" "$HERE/vision-detect.service.in" > "$UNIT_DIR/vision-detect.service"

if [ "$HAVE_IMU" = "1" ]; then
    sed "s|@HOME@|$HOME|g" "$HERE/vision-imu.service.in"      > "$UNIT_DIR/vision-imu.service"
    sed "s|@HOME@|$HOME|g" "$HERE/vision-madgwick.service.in" > "$UNIT_DIR/vision-madgwick.service"
fi

# 核心一步：linger 允许「用户未登录时也保持该用户的 systemd 实例运行」。
# 没有它，服务只在登录后才启动——上电不开机登录就收不到流。
# 不需要 sudo（对自己账号有权限），失败时给出可读的补救提示。
loginctl enable-linger "$USER" 2>/dev/null || echo "⚠️ enable-linger 失败，重启后需登录一次才会启动"

# 手动跑着的同名进程会和服务抢资源（摄像头是独占的，8000 端口也只能有一个），
# 先停掉。方括号是自排除技巧：正则 cam_no[d]e 匹配字面 cam_node，
# 而这条命令自己的命令行里写的是字面量 "cam_no[d]e"，不会匹配到自己。
stop_manual() {
    local pat="$1" name="$2"
    if pgrep -f "$pat" > /dev/null; then
        echo "停止手动启动的 $name …"
        pkill -f "$pat" || true
        sleep 1
    fi
}

stop_manual "vision_cam/lib/vision_cam/cam_no[d]e"          "cam_node"
stop_manual "vision_imu/lib/vision_imu/imu_nod[e]"          "imu_node"
stop_manual "vision_detect/lib/vision_detect/detect_nod[e]" "detect_node"
stop_manual "imu_filter_madgwick_nod[e]"                    "imu_filter_madgwick_node"
stop_manual "ros2 run imu_filter_madgwic[k]"                "ros2 run madgwick"

# daemon-reload：让 systemd 重新读刚写进去的单元文件（不 reload 会用旧内容）
systemctl --user daemon-reload

# enable：登记开机自启（创建 .wants 符号链接），但**不**立刻启动
# restart：立刻启动。用 restart 而不是 start，是为了覆盖「已在跑」的情况
systemctl --user enable vision-cam.service
systemctl --user restart vision-cam.service

if [ "$HAVE_IMU" = "1" ]; then
    systemctl --user enable vision-imu.service vision-madgwick.service
    systemctl --user restart vision-imu.service
    # 融合节点先起也没关系，IMU 校准 2 秒后开始出数就自然接上
    systemctl --user restart vision-madgwick.service
fi

systemctl --user enable vision-detect.service
systemctl --user restart vision-detect.service

# 等几秒让摄像头 open、IMU 校准、模型加载完成，再看状态才有意义
sleep 5

echo "--- 服务状态 ---"
for svc in vision-cam vision-imu vision-madgwick vision-detect; do
    if [ -f "$UNIT_DIR/${svc}.service" ]; then
        systemctl --user --no-pager status "${svc}.service" | head -5
        echo
    fi
done

echo "查看日志： journalctl --user -u vision-detect -f  /  -u vision-madgwick -f"
echo "停止服务： systemctl --user stop vision-cam vision-imu vision-madgwick vision-detect"
