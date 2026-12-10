#!/bin/bash
# ============================================================================
# 生成一份「可直接恢复」的备份快照（在 Windows Git Bash 里运行）
#
#   bash scripts/backup.sh                # 目录名用当天日期
#   bash scripts/backup.sh 2026-11-26     # 指定标签
#
# 产出：<项目上级目录>/backup/vision-<标签>/
#   01-主机端/     源码、脚本、已编译程序、桌面快捷方式、实际配置、网络配置
#   02-树莓派端/   源码、脚本、systemd 单元、已编译程序、实际配置、网络实况
#   03-配置脚本/   DDS/chrony 配置、部署与安装脚本、测试工具
#   04-依赖资源/   模型权重、依赖包版本清单
#   05-文档/       README、设计说明、验收记录、环境配置清单
#
# 为什么还要备份「已编译的可执行文件」：
#   源码有了不一定能一键恢复——别人（或未来的你）手上可能没有对应版本的
#   OpenCV/ROS 依赖。留一份二进制，至少能先跑起来验证系统本身是好的。
#   注意：二进制是分架构的（Pi 是 aarch64、主机是 x86_64），不能混用。
#
# 为什么「实际配置」要单独从真机上捞：
#   config/ 里的 wire.xml 是部署到机器上才生成的（仓库里只有 wire-host.xml /
#   wire-pi.xml 两个模板）；Pi 上还多一份 wire-wifi-fallback.xml，只在板子上。
#   这些文件决定了「白名单里填的是哪个地址」，丢了就得凭记忆重推一遍，
#   所以两台机器各存一份实际生效的，而不是只存仓库里的模板。
# ============================================================================

# 不用 -e：很多步骤是「能拷就拷，拷不到就跳过」，scp 失败不该中断整个备份
set -uo pipefail

HERE="$(cd "$(dirname "$0")" && pwd)"
PROJ="$(dirname "$HERE")"          # scripts/ 的上一级 = 项目根
ROOT="$(dirname "$PROJ")"          # 项目根的上一级 = 备份要放的地方
# 标签默认用当天日期；$(date +%Y-%m-%d) 在 Git Bash 里返回本地日期
STAMP="${1:-$(date +%Y-%m-%d)}"
# 备份根目录默认是 <项目上级>/backup/，可用 BACKUP_ROOT 改到别处
# （比如已经有一个叫 vision_backup/ 的历史目录，想继续往里加）
BACKUP_ROOT="${BACKUP_ROOT:-$ROOT/backup}"
DEST="$BACKUP_ROOT/vision-$STAMP"

# 两台机器的 ssh 目标，可用环境变量覆盖
PI_HOST="${PI_HOST:-pi}"
HOST_HOST="${HOST_HOST:-host}"

echo "备份到: $DEST"

# 同名快照先删掉：保证每次产出的都是「当前状态」，
# 不会因为上次残留而混进已删除的旧文件。
# 这里删的是 backup/vision-<日期>/ 这个由脚本自己创建的目录，不是用户数据。
[ -d "$DEST" ] && rm -rf "$DEST"

mkdir -p "$DEST/01-主机端/ros2_ws/src" "$DEST/01-主机端/scripts" \
         "$DEST/01-主机端/可执行文件" "$DEST/01-主机端/桌面快捷方式" \
         "$DEST/02-树莓派端/ros2_ws/src" "$DEST/02-树莓派端/scripts" \
         "$DEST/02-树莓派端/可执行文件" "$DEST/02-树莓派端/systemd" \
         "$DEST/03-配置脚本" "$DEST/04-依赖资源" "$DEST/05-文档"

# ── 01 主机端 ───────────────────────────────────────────────────────────────
# 源码直接 cp（本地就是母本），可执行文件用 scp 从真机上拉
cp -r "$PROJ/ros2_ws/src/vision_detect" "$PROJ/ros2_ws/src/vision_probe" \
      "$DEST/01-主机端/ros2_ws/src/"
cp -r "$PROJ/scripts/host" "$DEST/01-主机端/scripts/"

# 2>/dev/null || echo：主机没连上时不报错，只在输出里留一行提示。
# scp 的远端路径写在单引号里，防止本地 shell 展开 ~ 和 *
scp -q "$HOST_HOST":'~/vision_project/ros2_ws/install/vision_detect/lib/vision_detect/detect_node' \
    "$DEST/01-主机端/可执行文件/" 2>/dev/null || echo "  (跳过 detect_node，主机未连接)"
scp -q "$HOST_HOST":'~/vision_project/ros2_ws/install/vision_probe/lib/vision_probe/probe_node' \
    "$DEST/01-主机端/可执行文件/" 2>/dev/null || true
# 桌面快捷方式里的 Exec 是绝对路径，恢复时若家目录不同需要改
scp -q "$HOST_HOST":'~/Desktop/*.desktop' "$DEST/01-主机端/桌面快捷方式/" 2>/dev/null || true

# 实际生效的 DDS 配置：wire.xml 是部署时生成的，仓库里那两份是模板，不能代替它
scp -qr "$HOST_HOST":'~/vision_project/config' "$DEST/01-主机端/实际配置" 2>/dev/null \
    || echo "  (跳过 实际配置，主机未连接)"

# 有线口的静态 IP 存在 NetworkManager 里（/etc/NetworkManager/system-connections
# 是 root 600，读不到），但 nmcli 普通用户就能读。导成文本，恢复时照着写一遍即可。
# 'bash -s' + 带引号的 heredoc：整段脚本原样送到远端执行，$ 不会被本地 shell 展开
# （换过网卡的话，下面两处 enp1s0 要跟着改）
ssh "$HOST_HOST" 'bash -s' > "$DEST/01-主机端/网络配置.txt" 2>/dev/null <<'REMOTE'
CON=$(nmcli -t -f NAME,DEVICE con show --active 2>/dev/null | awk -F: '$2=="enp1s0"{print $1; exit}')
echo "# 连接名: $CON"
echo "# ipv4 关键项:"
nmcli -t con show "$CON" 2>/dev/null | grep -E '^ipv4\.(method|addresses|gateway|dns|never-default):'
echo
echo "# 当前地址:"
ip -4 -br addr show enp1s0
echo
echo "# 路由表:"
ip route show
REMOTE

# ── 02 树莓派端 ─────────────────────────────────────────────────────────────
cp -r "$PROJ/ros2_ws/src/vision_cam" "$PROJ/ros2_ws/src/vision_imu" \
      "$DEST/02-树莓派端/ros2_ws/src/"
cp -r "$PROJ/scripts/pi" "$DEST/02-树莓派端/scripts/"
scp -q "$PI_HOST":'~/vision_project/ros2_ws/install/vision_cam/lib/vision_cam/cam_node' \
    "$DEST/02-树莓派端/可执行文件/" 2>/dev/null || echo "  (跳过 cam_node，树莓派未连接)"
scp -q "$PI_HOST":'~/vision_project/ros2_ws/install/vision_imu/lib/vision_imu/imu_node' \
    "$DEST/02-树莓派端/可执行文件/" 2>/dev/null || echo "  (跳过 imu_node，树莓派未连接)"
# 备份「已安装」的 unit 而不是模板，因为里面的家目录已经替换过了，可直接用。
# 用 vision-*.service 通配：现在是 vision-cam + vision-imu 两个，以后加服务也自动带进来
scp -q "$PI_HOST":'~/.config/systemd/user/vision-*.service' \
    "$DEST/02-树莓派端/systemd/" 2>/dev/null || true
# 光有 unit 文件不够——还得知道哪几个是 enabled，否则恢复后开机不自启
ssh "$PI_HOST" 'systemctl --user list-unit-files "vision-*" 2>/dev/null' \
    > "$DEST/02-树莓派端/systemd/启用状态.txt" 2>/dev/null || true

# Pi 上的 config 比仓库多两份：wire.xml（当前生效）和 wire-wifi-fallback.xml（拔网线时用）
scp -qr "$PI_HOST":'~/vision_project/config' "$DEST/02-树莓派端/实际配置" 2>/dev/null \
    || echo "  (跳过 实际配置，树莓派未连接)"

# /etc/netplan/*.yaml 是 root 600，脚本不去碰 sudo（会卡在密码上），
# 所以这里只记录「跑起来之后的实况」：地址、掩码、默认路由走哪。
# 恢复时照 docs/环境配置清单.md 里的 netplan 片段重写，再用这份实况核对。
ssh "$PI_HOST" 'bash -s' > "$DEST/02-树莓派端/网络实况.txt" 2>/dev/null <<'REMOTE'
echo "# eth0 地址（应为静态 192.168.10.2/24）:"
ip -4 -br addr show eth0
echo
echo "# 默认路由（应走 wlan0；eth0 故意不设网关）:"
ip route show default
REMOTE

# ── 03 配置脚本 ─────────────────────────────────────────────────────────────
# "$PROJ/config/." 里的 /. 表示「目录内容」而不是目录本身，
# 否则会多出一层 config/config
cp -r "$PROJ/config/." "$DEST/03-配置脚本/"
cp "$PROJ/scripts/deploy.sh" "$PROJ/scripts/backup.sh" "$DEST/03-配置脚本/"
cp -r "$PROJ/scripts/setup" "$PROJ/scripts/tests" "$DEST/03-配置脚本/"

# ── 04 依赖资源 ─────────────────────────────────────────────────────────────
# 权重不进 git（太大），所以单独备份一份，恢复时不用再联网下载
scp -q "$HOST_HOST":'~/yolov8n.pt' "$DEST/04-依赖资源/" 2>/dev/null || echo "  (跳过 yolov8n.pt)"

# 顺手采集两端的运行时版本信息，写成文本清单。
# 这段最实用：半年后想复现「当时到底装了什么版本」时，只有这份记录能查到。
# { ... } > 文件：把整段的输出重定向进一个文件
{
    echo "=== 生成时间 ==="; date
    echo; echo "=== 主机 ==="
    # . /etc/os-release 后 $PRETTY_NAME 可用（注意这里用双引号是为了让它展开）
    ssh "$HOST_HOST" '. /etc/os-release; echo "OS: $PRETTY_NAME"; uname -r; echo "ROS: $(ls /opt/ros/)"; dpkg -l libopencv-dev 2>/dev/null | tail -1 | awk "{print \$2, \$3}"' 2>/dev/null
    echo "-- venv --"
    ssh "$HOST_HOST" '~/venv/bin/pip list 2>/dev/null | grep -Ei "^(torch|torchvision|ultralytics|opencv-python|numpy|fastapi|uvicorn)"' 2>/dev/null
    echo; echo "=== 树莓派 ==="
    ssh "$PI_HOST" '. /etc/os-release; echo "OS: $PRETTY_NAME"; uname -r; uname -m; echo "ROS: $(ls /opt/ros/)"; dpkg -l libopencv-dev v4l-utils i2c-tools 2>/dev/null | grep ^ii | awk "{print \$2, \$3}"' 2>/dev/null
    # 代码版本也记一笔：不用翻 git 就能知道这份快照对应哪个 commit、当时有没有未提交的改动
    echo; echo "=== 代码版本 ==="
    git -C "$PROJ" log -1 --format='%h %ad %s' --date=short 2>/dev/null
    git -C "$PROJ" status --short 2>/dev/null | head -5
} > "$DEST/04-依赖资源/依赖包版本清单.txt"

# ── 05 文档 ─────────────────────────────────────────────────────────────────
cp "$PROJ/README.md" "$DEST/05-文档/" 2>/dev/null || true
cp -r "$PROJ/docs/." "$DEST/05-文档/"
# 环境配置清单在顶层再放一份，恢复时第一眼能看到
cp "$PROJ/docs/环境配置清单.md" "$DEST/环境配置清单.md" 2>/dev/null || true

echo "--- 完成 ---"
du -sh "$DEST" 2>/dev/null
find "$DEST" -maxdepth 2 -type d | sed "s|$DEST|.|" | sort
