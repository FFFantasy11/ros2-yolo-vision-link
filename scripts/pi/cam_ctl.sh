#!/bin/bash
# ============================================================================
# 树莓派端状态与启停入口（对 systemd 用户服务的薄封装）
#
# 用法：bash scripts/pi/cam_ctl.sh {start|stop|restart|status|log}
#
# 为什么要这层封装：systemctl 要打一长串参数（--user、-u vision-cam），
# 日常用记不住。这里固定成子命令，另加一个 status 把「服务状态 / 进程 /
# 是否开机自启 / linger」四项一次列全——排障时这四个各查一遍很麻烦。
# ============================================================================

# 本脚本不 source ROS，所以 set -u 是安全的
set -uo pipefail

# ${1:-status}：不传参数时默认显示状态（最容易想做的事）
case "${1:-status}" in
    # 启动后等 2 秒再打状态：摄像头 open + 首帧需要时间，立刻查会显示 activating
    start)   systemctl --user start vision-cam && sleep 2 && systemctl --user --no-pager status vision-cam | head -6 ;;

    stop)    systemctl --user stop vision-cam && echo "已停止" ;;

    restart) systemctl --user restart vision-cam && sleep 2 && systemctl --user --no-pager status vision-cam | head -6 ;;

    status)
        # --quiet 让 is-active 只返回退出码不打印；用它来驱动 if 分支
        systemctl --user is-active --quiet vision-cam \
            && echo "服务: 运行中" || echo "服务: 未运行"

        # 这里查的是真实的进程名而不是服务名：服务显示 active 但进程没了
        # （例如卡在崩溃循环）时，只有这一步能看出来。
        # "cam_no[d]e" 的方括号是自排除技巧，避免 pgrep 匹配到本脚本自己。
        echo -n "进程: "
        pgrep -af "vision_cam/lib/vision_cam/cam_no[d]e" || echo "无"

        # is-enabled：是否 enable（开机自启）。enabled 才会 restart 后自动回来。
        echo -n "开机自启: "
        systemctl --user is-enabled vision-cam 2>/dev/null || echo "未启用"

        # linger：决定「不登录时用户服务能否运行」。
        # 这是树莓派能否上电即出流的关键，必须是 yes。
        echo -n "linger: "
        loginctl show-user "$USER" -p Linger --value
        ;;

    # -f 跟随模式，实时看日志，Ctrl-C 退出
    log)     journalctl --user -u vision-cam -f ;;

    *)
        echo "用法: bash $0 {start|stop|restart|status|log}"
        exit 1
        ;;
esac
