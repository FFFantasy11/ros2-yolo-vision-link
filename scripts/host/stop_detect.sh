#!/bin/bash
# ============================================================================
# 停止主机端检测服务
#
# 为什么用 pidfile 而不是 pkill -f "detect_node"：
#   pkill -f 会匹配到自己在跑的这条命令行（字符串里就有 detect_node），
#   把 SSH 会话一起杀掉 —— 实测踩过，退出码 255。
#   本脚本用 pidfile 精确定位，找不到时再用带方括号的正则兜底。
# ============================================================================

# 这里用 set -u 是安全的：本脚本不 source ROS 的 setup.bash
# （那个脚本会引用未定义变量，和 -u 冲突）。
set -uo pipefail

PIDFILE=/tmp/vision-detect.pid

# ---- 正常路径：pidfile 存在且进程还活着 -------------------------------------
if [ -f "$PIDFILE" ] && kill -0 "$(cat "$PIDFILE")" 2>/dev/null; then
    # 先发 SIGTERM（-15），让它有机会自己收尾：关 socket、销毁 rclpy 上下文
    kill "$(cat "$PIDFILE")" 2>/dev/null

    # 最多等 3 秒（10 × 0.3s），进程自己退出了就跳出循环
    for _ in $(seq 1 10); do
        kill -0 "$(cat "$PIDFILE")" 2>/dev/null || break
        sleep 0.3
    done

    # 还活着就 SIGKILL（-9）强杀。为什么需要这一步：
    # 推理线程卡在 torch 里时 SIGTERM 可能不响应。
    kill -0 "$(cat "$PIDFILE")" 2>/dev/null && kill -9 "$(cat "$PIDFILE")" 2>/dev/null

    rm -f "$PIDFILE"
    echo "已停止"
    exit 0
fi

# ---- 兜底路径：上次异常退出（崩溃 / 强杀 / 重启）没留 pidfile ----------------
rm -f "$PIDFILE"
# "detect_nod[e]" 的方括号是自排除技巧：正则 [e] 匹配 e，
# 但这条命令行本身的字面量是 "[e]"，不会匹配自己。
P=$(pgrep -f "vision_detect/detect_nod[e]" | head -1)
if [ -n "$P" ]; then
    kill "$P" 2>/dev/null
    sleep 1
    kill -9 "$P" 2>/dev/null
    echo "已停止（清理残留进程 $P）"
else
    echo "本来就没在跑"
fi
