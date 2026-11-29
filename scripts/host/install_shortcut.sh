#!/bin/bash
# ============================================================================
# 在主机桌面生成「双击运行」的启动 / 停止快捷方式
#
# 关键点（Ubuntu 24.04 / GNOME）：
#   1. .desktop 必须 chmod +x，否则双击只是用文本编辑器打开它
#   2. 必须标 metadata::trusted=true，否则 GNOME 会把它当「不受信任的启动器」，
#      双击时弹窗拒绝执行（这是最常见的「双击没反应」原因之一）
#   3. Exec 里不能用 ~，桌面启动器不经过 shell，不会展开波浪号，必须写绝对路径
# ============================================================================
set -euo pipefail

# 定位项目根：本脚本在 scripts/host/ 下，往上两级就是项目根。
# 用 $(cd ... && pwd) 而不是直接拼路，是为了把相对路径规范化成绝对路径——
# .desktop 的 Exec 必须是绝对路径，否则桌面环境找不到。
HERE="$(cd "$(dirname "$0")" && pwd)"
PROJ="$(cd "$HERE/../.." && pwd)"
DESK="$HOME/Desktop"

mkdir -p "$DESK"   # 有的最小化桌面环境没有 ~/Desktop 目录

# ---------------------------------------------------------------------------
# write_entry <文件名> <显示名> <说明> <要执行的绝对路径> <图标名>
# ---------------------------------------------------------------------------
write_entry() {
    local file="$1" name="$2" comment="$3" exec_path="$4" icon="$5"

    # 用未加引号的 EOF（heredoc 会展开变量），这样 $name/$exec_path 能填进去。
    # Terminal=false：不弹终端窗口，适合双击启动的后台服务。
    # 想看日志就改成 true，或者在终端手动跑脚本。
    cat > "$DESK/$file" <<EOF
[Desktop Entry]
Type=Application
Version=1.0
Name=$name
Comment=$comment
Exec=$exec_path
Icon=$icon
Terminal=false
Categories=Utility;
EOF

    # ① 执行位：没有它，GNOME 认为这不是可执行文件
    chmod +x "$DESK/$file"

    # ② 可信标记：GNOME 3.28+ 的安全策略要求。存在 gvfs metadata 里，
    # 所以 cp/mv 到别的机器后这个标记会丢，需要在那边重跑一次本脚本。
    # 2>/dev/null || true：非 GNOME 环境（如 KDE）没有 gio 的这套元数据，忽略即可。
    gio set "$DESK/$file" metadata::trusted true 2>/dev/null || true

    echo "已生成: $DESK/$file"
}

# 图标名取自系统的 Adwaita 图标主题，都是现成的，不用额外放图片文件
write_entry "YOLO视觉链路.desktop" \
    "YOLO 视觉链路" \
    "启动树莓派摄像头 + YOLO 实时检测网页" \
    "$PROJ/scripts/host/start_detect.sh" \
    "camera-photo"

write_entry "停止YOLO视觉链路.desktop" \
    "停止 YOLO 视觉链路" \
    "关闭主机端检测服务" \
    "$PROJ/scripts/host/stop_detect.sh" \
    "process-stop"

# 给被调用的脚本补执行位（从 Windows 同步过来的文件可能没有）
chmod +x "$PROJ/scripts/host/start_detect.sh" "$PROJ/scripts/host/stop_detect.sh" 2>/dev/null || true

echo
echo "提示：若桌面图标双击无反应，检查是否装了桌面图标扩展："
echo "  gnome-extensions list | grep -i ding || sudo apt install gnome-shell-extension-desktop-icons-ng"
