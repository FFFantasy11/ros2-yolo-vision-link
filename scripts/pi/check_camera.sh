#!/usr/bin/env bash
# ============================================================================
# 摄像头接入自检（在树莓派上跑）
#
# 目的不是「看一眼有没有图」，而是提前排除四类会让帧率莫名掉一半的问题：
#   1. 设备节点找错（插了别的 UVC 设备，video0 变成别人）
#   2. 用户不在 video 组（表现为 Permission denied）
#   3. USB 降速到 12Mbps（线材/接口问题，实测直接掉到 3fps）
#   4. 供电不足欠压（Pi 5 的通病，USB 口被限流到 600mA）
#
# 用法： bash scripts/pi/check_camera.sh [video设备，默认 /dev/video0]
#
# 全部检查项都是只读的，不会改任何配置，可以放心反复跑。
# ============================================================================

DEV="${1:-/dev/video0}"

# 打印带颜色的分节标题：\033[1m 是粗体，\033[0m 复位
line() { printf '\n\033[1m%s\033[0m\n' "$1"; }

# ---- ① 系统认出了哪些视频设备 ----------------------------------------------
# 一个 UVC 摄像头通常会占两个节点（video0 出图、video1 是 metadata），
# 看到两个不要以为插了两个摄像头。
line "① 设备列表"
v4l2-ctl --list-devices 2>/dev/null || echo "  v4l2-ctl 不可用：sudo apt install v4l-utils"

# ---- ② 目标设备节点是否存在 ------------------------------------------------
line "② 目标设备 $DEV"
if [ -e "$DEV" ]; then
  echo "  存在"
  ls -l "$DEV"     # 看属主/属组是不是 root:video，这是权限判断的依据
else
  echo "  ✗ 不存在，检查上面的设备列表，或换 USB 口后重试"
fi

# ---- ③ 当前用户是否在 video 组 ---------------------------------------------
# id -nG 列出所属组名；grep -qw 要求整词匹配（避免 video1 之类误判）
line "③ 权限"
if id -nG | grep -qw video; then
  echo "  ✓ 当前用户属于 video 组"
else
  echo "  ✗ 不在 video 组，会报 Permission denied"
  echo "    修复： sudo usermod -aG video \$USER  然后注销重新登录"
fi

# ---- ④ 支持哪些像素格式与分辨率 --------------------------------------------
# 重点看有没有 YUYV 640x480@20fps。若 YUYV 最高只有 10fps 而 MJPG 有 30fps，
# 说明这个模组的 YUYV 带宽不够，得改用 MJPG（本项目实测相反）。
line "④ 格式支持（重点看 MJPG / YUYV 两行的最高帧率）"
v4l2-ctl -d "$DEV" --list-formats-ext 2>/dev/null | head -30

# ---- ⑤ USB 链路速度 --------------------------------------------------------
# 480M = High Speed(USB2)，5000M/10000M = SuperSpeed(USB3)。
# 摄像头本身多是 USB2 设备，看到 480M 是正常的；
# 但看到 12M（Full Speed）就是线材或口的问题，必须换。
line "⑤ USB 链路速度"
lsusb -t 2>/dev/null | grep -iE 'uvc|cam|video|5000M|480M|12M' || echo "  lsusb -t 无输出"

# ---- ⑥ 供电与降频（Pi 5 专有）----------------------------------------------
line "⑥ 供电与降频状态（Pi 5 专有）"
if command -v vcgencmd >/dev/null 2>&1; then
  # throttled 是位掩码：0x0 健康；出现过欠压/降频会留下历史位
  echo -n "  throttled 标志位: "; vcgencmd get_throttled
  echo "    0x0 = 健康。出现 0x50000/0x50005 表示曾经欠压或降频"
  echo "    → 必须用官方 27W(5V/5A) 电源，普通 5V/3A 会把 USB 口限流到 600mA"
  echo -n "  核心温度: "; vcgencmd measure_temp
else
  echo "  vcgencmd 不可用（非树莓派系统？）"
fi

# ---- ⑦ 内核日志里的供电/USB 异常 -------------------------------------------
# over-current = 电流超限（供电不够），under-voltage = 欠压，
# "device descriptor read/64, error -71" 这类通常是线材接触不良。
line "⑦ 最近的 USB 异常（有 over-current 就是供电不够）"
dmesg 2>/dev/null | grep -iE 'over-current|under-voltage|device descriptor read|reset .*device|uvcvideo' | tail -12 || \
  echo "  需要 sudo 才有输出： sudo dmesg | grep -iE 'over-current|under-voltage'"

# ---- ⑧ 采集节点的系统依赖 --------------------------------------------------
# dpkg -s 查包是否已安装（比 dpkg -l | grep 更可靠，不依赖输出格式）
line "⑧ 采集节点依赖"
for p in v4l-utils libopencv-dev; do
  if dpkg -s "$p" >/dev/null 2>&1; then echo "  ✓ $p"; else echo "  ✗ $p 未安装（sudo apt install $p）"; fi
done
echo
echo "  vision_cam 直接走 V4L2，不依赖 usb_cam / v4l2_camera 等 ROS 摄像头包。"
