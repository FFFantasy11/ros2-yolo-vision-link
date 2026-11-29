#!/bin/bash
# ============================================================================
# 启动主机端检测服务并打开浏览器（桌面快捷方式「YOLO 视觉链路」调用的就是它）
#
# 行为：
#   1. 已在跑 -> 直接开浏览器，不重复起进程（避免抢 8000 端口）
#   2. 没在跑 -> 后台起 detect_node，等 /health 通，再开浏览器
#   3. 起不来 -> 弹桌面通知并把日志末尾贴出来
#
# 为什么用 setsid + nohup：
#   脚本退出后节点要继续跑，关掉终端也不受影响。setsid 让它脱离当前会话
#   （不受终端关闭信号影响），nohup 免疫 SIGHUP，两者叠起来才稳。
# ============================================================================

# 注意：这里**不能**用 set -u。
# ROS 的 setup.bash 会引用未定义变量 AMENT_TRACE_SETUP_FILES，一开 -u
# 脚本就会在 source 那一行静默退出——桌面双击的表现是「毫无反应」。
# 之前踩过这个坑，排查花了很久，所以这里只开 pipefail。
set -o pipefail

# ---- 可配置项（都可用环境变量覆盖，方便换机器/换路径）----------------------
PROJ="${VISION_PROJECT:-$HOME/vision_project}"   # 项目根目录
WS="$PROJ/ros2_ws"                               # 工作空间
URL="http://127.0.0.1:8000"                      # 本机健康检查地址
LOG=/tmp/vision-detect.log                       # 节点 stdout/stderr
PIDFILE=/tmp/vision-detect.pid                   # 记录 pid，防止重复启动
PY="${VISION_PYTHON:-$HOME/venv/bin/python3}"    # 带 torch/ultralytics 的解释器

# 用 xdg-open 交给桌面环境决定用哪个浏览器。
# 放到后台并重定向输出：有的桌面环境 xdg-open 会阻塞到浏览器退出。
open_browser() {
    command -v xdg-open > /dev/null && xdg-open "$URL" > /dev/null 2>&1 &
}

# 判断 pidfile 里记的进程是否真的还活着。
#   [ -f ]      文件存在吗
#   kill -0 p   只发信号 0（不发真信号），进程存在则返回 0
# 不用 pgrep 判断是因为 pgrep 会匹配到自己这条命令行。
pid_alive() {
    [ -f "$PIDFILE" ] || return 1
    local p
    p=$(cat "$PIDFILE" 2>/dev/null)
    [ -n "$p" ] && kill -0 "$p" 2>/dev/null
}

# ---- 分支一：已经在跑 -------------------------------------------------------
if pid_alive; then
    echo "已在运行 (pid $(cat "$PIDFILE"))，直接打开页面"
    open_browser
    exit 0
fi

# ---- 分支二：venv 不存在，直接报错退出（避免后面一长串看不懂的 ImportError）--
if [ ! -x "$PY" ]; then
    msg="找不到 $PY（YOLO 推理依赖 venv 里的 ultralytics/torch）"
    echo "$msg"
    # notify-send 在桌面双击场景下才会被看到；没有该命令时静默失败
    notify-send "视觉链路启动失败" "$msg" 2>/dev/null
    exit 1
fi

# ---- 分支三：端口没响应 -> 真正启动 ----------------------------------------
# 先探测 /health 而不是直接起进程：可能节点是手动跑的、pidfile 丢了，
# 这时再起一个会撞 8000 端口。
if ! curl -s --max-time 1 "$URL/health" > /dev/null 2>&1; then
    rm -f "$PIDFILE"

    # 让 ros2 的命令和环境变量可用（顺序不能反：先底层再本工作空间）
    source /opt/ros/jazzy/setup.bash
    source "$WS/install/setup.bash"

    # DDS 绑定到有线口。没有这个文件（比如纯 WiFi 运行）就不设，走默认传输。
    # 这样别人克隆下来不配网线也能直接跑。
    if [ -f "$PROJ/config/wire.xml" ]; then
        export FASTRTPS_DEFAULT_PROFILES_FILE="$PROJ/config/wire.xml"
    fi

    # 关键点：用 venv 解释器显式执行脚本，而不是 ros2 run。
    # 因为 colcon 生成的 detect_node 首行 shebang 指向系统 python3，那里没有 torch。
    #   setsid nohup ... &   脱离会话，脚本退出后仍运行
    #   > "$LOG" 2>&1        标准输出和错误都进同一个日志文件
    #   < /dev/null          显式给空输入，否则后台进程可能占着终端不放
    setsid nohup "$PY" \
        "$WS/install/vision_detect/lib/vision_detect/detect_node" \
        --ros-args \
        --params-file "$WS/install/vision_detect/share/vision_detect/config/detect.yaml" \
        > "$LOG" 2>&1 < /dev/null &

    # YOLO 权重加载 + DDS 发现约 5~10s，这里最多等 25s（50 次 × 0.5s）。
    # 轮询 /health 而不是 sleep 固定时间：冷启动 1.8s 时不必白等 10s。
    for _ in $(seq 1 50); do
        if curl -s --max-time 1 "$URL/health" > /dev/null 2>&1; then
            break
        fi
        sleep 0.5
    done
fi

# ---- 结果判定 ---------------------------------------------------------------
if curl -s --max-time 2 "$URL/health" > /dev/null 2>&1; then
    # 记 pid 供下次/停止脚本使用。
    # "detect_nod[e]" 里的方括号是技巧：正则里 [e] 只匹配 e，
    # 但字面量 "detect_nod[e]" 不会匹配自己，避免 pgrep 抓到本脚本。
    pgrep -f "vision_detect/detect_nod[e]" | head -1 > "$PIDFILE"
    echo "已启动 (pid $(cat "$PIDFILE"))：$URL"
    open_browser
else
    # 失败时把日志尾巴打出来——桌面双击看不到日志，这是唯一线索
    tail -20 "$LOG" 2>/dev/null
    notify-send "视觉链路启动失败" "详见 $LOG" 2>/dev/null
    exit 1
fi
