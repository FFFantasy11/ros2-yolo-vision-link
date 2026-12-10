#!/bin/bash
# ============================================================================
# 启动/停止主机端姿态融合（imu_filter_madgwick）
#
# 用法：
#   ./start_imu_fusion.sh          启动（已在跑则不重复起）
#   ./start_imu_fusion.sh stop     停止
#   ./start_imu_fusion.sh status   查看状态
#
# 数据流：
#   树莓派 imu_node --/imu/data_raw--> 本节点 --/imu/data--> 使用方
#
# 为什么用 use_mag:=false：
#   imu_filter_madgwick 默认 use_mag=true，会一直等磁力计数据，
#   而 MPU6050 是六轴、没有磁力计。不关掉这个开关，节点会静默地
#   什么都不发布——看上去"起来了"，实际没有输出。
# ============================================================================

set -o pipefail

PROJ="${VISION_PROJECT:-$HOME/vision_project}"
WS="$PROJ/ros2_ws"
LOG=/tmp/vision-imu-fusion.log
PIDFILE=/tmp/vision-imu-fusion.pid

# 融合参数
# 话题名是 imu_filter_madgwick 2.x 写死的约定，改不了参数，只能靠 remap：
#   输入 imu/data_raw  ->  输出 imu/data
# 所以树莓派端 imu.yaml 的 topic 也必须是 /imu/data_raw。
IMU_TOPIC=/imu/data_raw
OUT_TOPIC=/imu/data               # 融合后的话题，使用方订阅这个
GAIN=0.1                          # Madgwick 的 beta：越大越信陀螺、越小越信加速度

pid_alive() {
    [ -f "$PIDFILE" ] || return 1
    local p
    p=$(cat "$PIDFILE" 2>/dev/null)
    [ -n "$p" ] && kill -0 "$p" 2>/dev/null
}

do_stop() {
    local killed=0

    # ---- 第一层：按 pidfile 优雅停止 ----
    if pid_alive; then
        local p
        p=$(cat "$PIDFILE")
        kill "$p" 2>/dev/null
        # 给它 2 秒优雅退出，还赖着就强杀
        for _ in $(seq 1 20); do
            kill -0 "$p" 2>/dev/null || break
            sleep 0.1
        done
        kill -0 "$p" 2>/dev/null && kill -9 "$p" 2>/dev/null
        killed=1
    fi
    rm -f "$PIDFILE"

    # ---- 第二层：无条件兜底清理 ----
    # 为什么必须无条件做，而不是只在 pidfile 失效时才做：
    #   pidfile 只记录一个 pid，但 restart、手动 ros2 run、调试脚本
    #   都可能留下孤儿实例。多个 madgwick 同时发布 /imu/data 时，
    #   订阅方会交替收到不同实例的姿态，表现为"姿态在乱跳"，
    #   几乎不可能从数据本身看出原因（本次调试就栽在这里）。
    #
    # pattern 里的方括号是必须的：正则 imu_filter_madgwick_nod[e] 只匹配
    # 字面 "imu_filter_madgwick_node"，而 pkill 自己的命令行里写的是
    # "...nod[e]"，不匹配，所以不会自杀。
    # 反过来若写成裸串 "imu_filter_madgwick"，就会把任何命令行含这段文字的
    # 进程一起杀掉（包括正在手工排查它的 shell），实测踩过这个坑。
    if pgrep -f "imu_filter_madgwick_nod[e]" > /dev/null 2>&1 \
       || pgrep -f "ros2 run imu_filter_madgwic[k]" > /dev/null 2>&1; then
        pkill -f "imu_filter_madgwick_nod[e]" 2>/dev/null
        pkill -f "ros2 run imu_filter_madgwic[k]" 2>/dev/null
        killed=1
    fi

    if [ "$killed" -eq 1 ]; then
        sleep 1
        echo "已停止"
    else
        echo "本来就没在跑"
    fi
}

do_status() {
    if pid_alive; then
        echo "运行中 (pid $(cat "$PIDFILE"))"
        echo "日志: $LOG"
        tail -5 "$LOG" 2>/dev/null
    else
        echo "未运行"
        return 1
    fi
}

start_fusion() {
    # ---- 先清掉"未登记"的实例 ----
    # 如果 pidfile 丢了但进程还在，直接启动会变成两个实例同时发布，
    # 订阅方看到的就是两套姿态交替，症状是"数值在跳"而不是"收不到"。
    # 这种情况比启动失败更难查，所以在入口处就处理掉。
    if ! pid_alive; then
        local stray
        stray=$(pgrep -f "imu_filter_madgwick_nod[e]" | wc -l)
        if [ "$stray" -gt 0 ]; then
            echo "发现 $stray 个未登记的 madgwick 进程，先清理再启动"
            pkill -f "imu_filter_madgwick_nod[e]" 2>/dev/null
            pkill -f "ros2 run imu_filter_madgwic[k]" 2>/dev/null
            sleep 1
        fi
    fi

    if pid_alive; then
        echo "已在运行 (pid $(cat "$PIDFILE"))，不重复启动"
        return 0
    fi

    source /opt/ros/jazzy/setup.bash || { echo "找不到 /opt/ros/jazzy"; return 1; }
    [ -f "$WS/install/setup.bash" ] && source "$WS/install/setup.bash"

    # ---- DDS 绑定有线口（有前提）----
    # wire.xml 的白名单写死了 192.168.10.1。这个地址在"没插网线"时并不存在，
    # Fast DDS 会把 UDP 传输整体过滤掉，节点照常启动、话题照常注册，
    # 但一个字节都收不到——日志里只有一行 whitelist filtered out。
    # 所以这里不只看文件在不在，还要确认那个地址真的在本机网卡上。
    if [ -f "$PROJ/config/wire.xml" ]; then
        local addr
        addr=$(grep -o '<address>[0-9.]*</address>' "$PROJ/config/wire.xml" 2>/dev/null \
               | head -1 | sed 's/<[^>]*>//g')
        if [ -n "$addr" ] && ip -4 addr show 2>/dev/null | grep -q "inet $addr/"; then
            export FASTRTPS_DEFAULT_PROFILES_FILE="$PROJ/config/wire.xml"
            echo "DDS 绑定有线口: $addr"
        else
            echo "未检测到有线地址 ${addr:-?}，DDS 走默认传输（WiFi/全部网卡）"
        fi
    fi

    # setsid + nohup：脚本退出后节点继续跑，关终端不影响
    #
    # 这里**不传 imu_topic 参数**：2.x 版根本没有这个参数（ros2 param list 里
    # 看不到它），传了只会多出一条"未声明的参数"警告，而节点仍然订阅默认的
    # imu/data_raw。既然树莓派端也发 /imu/data_raw，两边天然对上，无需 remap。
    #
    # constant_dt 是必须的（实测过不设会发散）：
    #   madgwick 默认用消息头时间差当积分步长。上游只要有一次调度抖动——
    #   实测 Python 发布脚本出现过一次 276 ms 的空档——单步积分就会把姿态
    #   翻过去，之后再也收敛不回来（输出四元数直接变成 175° 的错误姿态）。
    #   设成 0.01 后固定按 100 Hz 积分：丢帧只意味着"时间轴略慢"，
    #   姿态本身不会崩。真正的频率稳定性由 imu_node 的定时器保证。
    setsid nohup ros2 run imu_filter_madgwick imu_filter_madgwick_node --ros-args \
        -p use_mag:=false \
        -p world_frame:=enu \
        -p gain:=$GAIN \
        -p constant_dt:=0.01 \
        -p publish_tf:=false \
        > "$LOG" 2>&1 < /dev/null &

    # 等节点把自己的进程登记进 ROS 图（通常 1~2 秒）
    sleep 3

    # "nod[e]" 的写法避免 pgrep 匹配到本脚本自己的命令行
    local p
    p=$(pgrep -f "imu_filter_madgwick_nod[e]" | head -1)
    if [ -n "$p" ]; then
        echo "$p" > "$PIDFILE"
        echo "已启动 (pid $p)"
        echo "  订阅 $IMU_TOPIC -> 发布 $OUT_TOPIC"
        echo "  日志: $LOG"
        return 0
    fi

    echo "启动失败，日志末尾："
    tail -20 "$LOG" 2>/dev/null
    return 1
}

case "${1:-start}" in
    start)  start_fusion ;;
    stop)   do_stop ;;
    status) do_status ;;
    restart) do_stop; sleep 1; start_fusion ;;
    *)
        echo "用法: $0 [start|stop|status|restart]"
        exit 2
        ;;
esac
