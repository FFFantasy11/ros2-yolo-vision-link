#!/usr/bin/env bash
# ============================================================================
# find-host.sh — 按网卡 MAC 定位主机当前 IP（在 Windows Git Bash 里跑）
#
# 背景：主机走 DHCP（手机热点 / 路由器），重启后 IP 会变，ssh 别名就连不上了。
# 本脚本靠网卡 MAC 认机器——MAC 是硬件地址，换 IP 也不变：
#   ① 先从 ipconfig 里读出本机所在的 /24 网段
#   ② 对这个网段的 1~254 逐个发 ping（触发 ARP 解析）
#   ③ 再从 arp -a 的表里按 MAC 倒查，得到 IP
#
# 用法：
#   bash find-host.sh aa-bb-cc-dd-ee-ff              # 只找，不改配置
#   bash find-host.sh aa-bb-cc-dd-ee-ff --apply      # 找到后写回 ~/.ssh/config
#
# 可选环境变量：
#   SSH_ALIAS=host        要更新的 ~/.ssh/config 里的 Host 别名
#   SSH_USER=me           登录用户名（默认取当前 Windows 用户）
#
# 查 MAC：在目标主机上跑 `ip link`，看 link/ether 后面那 6 组十六进制。
# ============================================================================

# 第 1 个参数是 MAC，也支持 HOST_MAC 环境变量传入；三个来源都为空时打印用法
MAC="${1:-${HOST_MAC:-}}"
APPLY=0
[ "${2:-}" = "--apply" ] && APPLY=1

if [ -z "$MAC" ]; then
    echo "用法: bash $0 <MAC地址> [--apply]"
    echo "例:   bash $0 aa-bb-cc-dd-ee-ff --apply"
    exit 1
fi

SSH_ALIAS="${SSH_ALIAS:-host}"
SSH_USER="${SSH_USER:-$USER}"

# MAC 归一化：统一成小写、用连字符分隔。
# tr ':' '-' 是因为 ipconfig 输出 88-xx-xx、ip link 输出 88:xx:xx，两种写法都要能匹配。
mac_norm=$(echo "$MAC" | tr 'A-Z' 'a-z' | tr ':' '-')

# 本机所有 IPv4 网段（只取前三段，即 /24）。
#   ipconfig 输出是 GBK 编码，先 iconv 转 UTF-8，否则 grep 中文会乱码
#   grep -oE 只提取点分十进制地址
#   grep -vE '^(255|0)\.' 去掉广播地址和 0.0.0.0
#   sort -u 去重（每块网卡会重复出现网关、掩码、自身 IP）
#   awk 排除 VirtualBox 的 192.168.56/119 这类虚拟网卡——扫它们纯属浪费时间
prefixes=$(ipconfig 2> /dev/null | iconv -f gbk -t utf-8 2> /dev/null \
    | grep -oE '([0-9]{1,3}\.){3}[0-9]{1,3}' \
    | grep -vE '^(255|0)\.' | sort -u \
    | awk -F. 'NF==4 && !($1==192 && $2==168 && ($3==56||$3==119)) {print $1"."$2"."$3}')

# { ...; exit 1; } 是「条件不满足就退出」的紧凑写法
[ -z "$prefixes" ] && { echo "读不到本机网段，先跑 ipconfig 看看网络是否连着"; exit 1; }

echo "本机所在网段：$(echo $prefixes | tr '\n' ' ')"
echo "正在按 MAC $mac_norm 扫描……"

found=""
for p in $prefixes; do
    # 关键技巧：254 个 ping 全部丢到后台并发执行，然后用 wait 等它们全部结束。
    # 串行 ping 每个 200ms，整个网段要 50 秒；并发只要 200ms 左右。
    # 目的不是等对方回应，而是逼本机发出 ARP 请求、把结果写进 ARP 缓存。
    for i in $(seq 1 254); do
        ping -n 1 -w 200 "$p.$i" > /dev/null 2>&1 &
    done
    wait

    # arp -a 输出形如「192.168.10.2   88-xx-xx-xx-xx-xx   动态」
    # grep -i 忽略大小写，再用 grep -oE 从命中行里取出 IP
    hit=$(arp -a 2> /dev/null | iconv -f gbk -t utf-8 2> /dev/null \
        | grep -i "$mac_norm" | grep -oE '([0-9]{1,3}\.){3}[0-9]{1,3}' | head -1)
    if [ -n "$hit" ]; then found="$hit"; break; fi
done

if [ -z "$found" ]; then
    echo "没找到。可能原因："
    echo "  1) 目标机器没开机 / 不在同一网段"
    echo "  2) 路由器开了客户端隔离（AP isolation），同网段互相看不见"
    echo "  → 在目标机器上跑 ip a，或看系统设置里的 IPv4 地址"
    exit 2
fi

echo "找到：$found"

# 把新 IP 加进 known_hosts，否则第一次 ssh 会卡在 yes/no 提问上。
# ssh-keygen -F 查是否已存在（存在就不重复加，避免 known_hosts 无限膨胀）。
ssh-keygen -F "$found" > /dev/null 2>&1 || ssh-keyscan -H "$found" >> ~/.ssh/known_hosts 2> /dev/null

# BatchMode=yes：禁止任何交互提问，让它「能用就直接成功、不能用就立刻失败」，
# 否则脚本会停在密码提示处等人输入。
if ssh -o BatchMode=yes -o ConnectTimeout=10 "$SSH_USER@$found" true 2> /dev/null; then
    echo "SSH 免密登录：正常"
else
    echo "SSH 能连但免密失败 —— 检查公钥是否在目标机器的 ~/.ssh/authorized_keys 里"
fi

if [ "$APPLY" -eq 1 ]; then
    [ -f ~/.ssh/config ] || { echo "没有 ~/.ssh/config，先手动建一个 Host $SSH_ALIAS 段落"; exit 1; }

    # 改配置前先备份，改坏了还能退回去
    cp ~/.ssh/config ~/.ssh/config.bak 2> /dev/null

    # 这一条 sed 由两段命令组成（用 ; 分隔）：
    #   第 1 段 s/^\(Host alias\)/\1/ 是空操作，只是为了把光标定位到该行
    #   第 2 段 /^Host alias/,/^Host / s/.../.../  是「地址范围替换」：
    #     只在从 "Host alias" 到下一个 "Host " 之间的范围内，把 HostName 那行改掉。
    # 用范围限制是为了不影响配置文件里其他 Host 段落。
    sed -i "s/^\(Host $SSH_ALIAS\)/\1/; /^Host $SSH_ALIAS/,/^Host / s/^\( *HostName \).*/\1$found/" ~/.ssh/config
    echo "已更新 ~/.ssh/config（备份在 ~/.ssh/config.bak）"
    grep -A3 "^Host $SSH_ALIAS" ~/.ssh/config
else
    echo "想自动改配置就加 --apply"
fi
