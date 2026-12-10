#!/bin/bash
# ============================================================================
# 一键把项目同步到两台机器（并按需编译）
#
# 在 Windows 的 Git Bash 里运行（依赖 ssh/scp/tar，Git for Windows 自带），
# 也可以在任意 Linux 上运行：
#   bash scripts/deploy.sh pi            只同步树莓派
#   bash scripts/deploy.sh host          只同步主机
#   bash scripts/deploy.sh all           两端都同步
#   bash scripts/deploy.sh all --build   同步并重新编译
#
# 为什么用 tar 管道而不是 scp -r：
#   scp -r src host:已有/src/ 会把 src 再套一层成 src/src。
#   tar 管道只会覆盖同名文件，不会产生嵌套目录。
#
# 注意：这里同步的是**源码**，不同步 build/install。编译产物按架构区分
#       （Pi 是 aarch64、主机是 x86_64），混传会直接跑不起来。
# ============================================================================

# -e 任一命令失败就退出（避免「同步失败了还在编译」）
# -u 用未定义变量直接报错（拼错变量名能立刻发现）
# -o pipefail 管道中任意一段失败都算失败（tar | ssh 这种写法必须开）
set -euo pipefail

# 脚本自己所在目录的绝对路径。$(dirname "$0") 在通过 bash scripts/deploy.sh
# 调用时可能是相对路径，所以再 cd 进去 pwd 一次做规范化。
HERE="$(cd "$(dirname "$0")" && pwd)"
# 项目根目录 = scripts/ 的上一级
PROJ="$(dirname "$HERE")"

TARGET="${1:-all}"     # 第 1 个参数，默认 all
BUILD="${2:-}"         # 第 2 个参数，只认 --build

# 两台机器怎么连：优先用环境变量，其次用 ~/.ssh/config 里的别名
#   PI_HOST=pi@192.168.10.2 HOST_HOST=me@192.168.1.20 bash scripts/deploy.sh all --build
# ${VAR:-默认值} 是「VAR 没设或为空时取默认值」的写法
PI_HOST="${PI_HOST:-pi}"
HOST_HOST="${HOST_HOST:-host}"

# ---------------------------------------------------------------------------
# sync_one <ssh 目标> <DDS 配置后缀 pi|host> <要编译的包名，空格分隔>
# ---------------------------------------------------------------------------
sync_one() {
    local ssh_host="$1" wire="$2" pkgs="${3:-}"

    echo "==> 同步到 $ssh_host"

    # tar -C 目录 -cf -：在 $PROJ 下打包这几个路径，输出到 stdout（- 表示标准输出）
    # | ssh ... tar -C ~/vision_project -xf -：对端从 stdin 解包
    # 结果：覆盖同名文件、保留目录结构、不产生 src/src 嵌套。
    # 之所以列目录而不打包整个项目：build/install 有几百 MB，没必要每次传。
    tar -C "$PROJ" -cf - ros2_ws/src scripts config docs \
        | ssh "$ssh_host" 'mkdir -p ~/vision_project && tar -C ~/vision_project -xf -'

    # 两端有线口 IP 不同（主机 192.168.10.1、Pi 192.168.10.2），
    # 各自的 DDS 白名单不能混用，所以仓库里存两份，部署时按机器挑一份
    # 复制成通用的 wire.xml（代码里只认这个名字）。
    # 末尾的 chmod 给脚本补执行位（tar 在 Windows 上可能丢掉权限位）。
    ssh "$ssh_host" "cp ~/vision_project/config/wire-$wire.xml ~/vision_project/config/wire.xml \
        && chmod +x ~/vision_project/scripts/*/*.sh ~/vision_project/scripts/tests/*.py 2>/dev/null || true"
    echo "    wire.xml <- wire-$wire.xml"

    if [ "$BUILD" = "--build" ]; then
        echo "==> 编译 $ssh_host ($pkgs)"
        # source setup.bash 之后 colcon 才在 PATH 里。
        # --packages-select：只编指定包，几十秒能完；不写会把整个工作空间重编一遍。
        # -DCMAKE_BUILD_TYPE=Release：C++ 包必须开，否则 -O0 会让探针统计失真。
        # 2>&1 | tail -8：只留最后 8 行，避免刷屏；有错误时错误也在末尾，够看。
        ssh "$ssh_host" "cd ~/vision_project/ros2_ws && source /opt/ros/jazzy/setup.bash && colcon build --packages-select $pkgs --cmake-args -DCMAKE_BUILD_TYPE=Release 2>&1 | tail -8"
    fi
}

case "$TARGET" in
    # sync_one <ssh目标> <DDS配置后缀> <要编译的包>
    # Pi 上有两个 C++ 包：采集（vision_cam）与 IMU 采集（vision_imu）
    pi)   sync_one "$PI_HOST"   pi   "vision_cam vision_imu" ;;
    # 主机上有两个包：Python 的 detect（不编译，只安装）和 C++ 的 probe（要编译）
    host) sync_one "$HOST_HOST" host "vision_detect vision_probe" ;;
    all)
        # 先 Pi 后主机：主机节点启动时就要收流，Pi 先起来发现更快
        sync_one "$PI_HOST"   pi   "vision_cam vision_imu"
        sync_one "$HOST_HOST" host "vision_detect vision_probe"
        ;;
    *)
        echo "用法: PI_HOST=<pi 的 ssh 别名> HOST_HOST=<主机 ssh 别名> bash $0 {pi|host|all} [--build]"
        exit 1
        ;;
esac

echo "完成"
