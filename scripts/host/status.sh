#!/bin/bash
# ============================================================================
# 主机端状态检查：进程 / 端口 / 收帧数 / 与 Pi 的链路帧率
#
# 排障顺序建议（本脚本从上到下就是这个顺序）：
#   服务在跑？→ 端口在听？→ health 里 frames 在涨？→ 话题有帧率？
#   前四项都对但网页没画面，问题就在浏览器侧（刷新 / 控制台报错）。
# ============================================================================

# 不能用 set -u：下面要 source ROS 的 setup.bash，它引用了未定义变量。
set -o pipefail

PROJ="${VISION_PROJECT:-$HOME/vision_project}"
URL="http://127.0.0.1:8000"
PIDFILE=/tmp/vision-detect.pid

# ---- 1. 进程 ---------------------------------------------------------------
# kill -0 只探测进程是否存在，不发真信号。
if [ -f "$PIDFILE" ] && kill -0 "$(cat "$PIDFILE")" 2>/dev/null; then
    echo "服务: 运行中 (pid $(cat "$PIDFILE"))"
else
    echo "服务: 未运行"
fi

# ---- 2. 端口 ---------------------------------------------------------------
# ss -tln 列出 TCP 监听端口；grep -c 数有几个匹配。
# 正常应该是 1 个。出现 2 个说明起了两个进程（旧进程没退干净）。
echo "端口: $(ss -tln 2>/dev/null | grep -c ':8000 ') 个监听"

# ---- 3. 健康接口 -----------------------------------------------------------
# /health 返回一段 JSON，里面有 frames（累计收帧数）和推理耗时。
# 判断要点：**隔几秒再看一次，数字在涨才算链路活着**。
# 数字停住 = 主机节点没问题，是 Pi 端没发（去 Pi 上看 systemctl --user status vision-cam）。
echo -n "健康: "
curl -s --max-time 4 "$URL/health" || echo "(无响应)"
echo

# ---- 4. 话题帧率 -----------------------------------------------------------
echo -n "话题: "
source /opt/ros/jazzy/setup.bash 2>/dev/null
source "$PROJ/ros2_ws/install/setup.bash" 2>/dev/null

# DDS 绑定到有线口；没有这个文件（比如纯 WiFi 运行）就不设，走默认传输。
if [ -f "$PROJ/config/wire.xml" ]; then
    export FASTRTPS_DEFAULT_PROFILES_FILE="$PROJ/config/wire.xml"
fi

# timeout 一定会返回非 0（它到点就杀进程），所以不能写成 A || echo "没收到"：
# 那样即使 ros2 topic hz 正常输出了，命令整体仍算失败，永远走 echo 分支。
# 正确做法是把输出存到变量里，再判断变量是否为空（末尾 || true 是为了
# 不让 set -o pipefail 把 timeout 的非 0 当成脚本失败）。
HZ=$(timeout 6 ros2 topic hz /image_raw/compressed 2>/dev/null | grep -m1 "average rate" || true)
echo "${HZ:-6 秒内没收到帧（检查 Pi 端）}"
