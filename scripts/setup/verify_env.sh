#!/usr/bin/env bash
# ============================================================================
# verify_env.sh — 环境自检：确认这台机器具备跑本项目的基本条件
#
#   bash scripts/setup/verify_env.sh          # 在主机上跑（含推理依赖检查）
#   bash scripts/setup/verify_env.sh --pi     # 在树莓派上跑（含摄像头检查）
#
# 不需要 sudo，可反复运行。每一项输出 [ OK ] / [FAIL] / [WARN]，
# 退出码 = 失败项数（0 表示可以开工），所以也能直接嵌进 CI 或部署脚本：
#   bash scripts/setup/verify_env.sh || echo "环境没准备好"
#
# 设计原则：只检查「本项目真正需要」的东西。
# 全量检查一个 Ubuntu 会列几百项，噪音太大反而没人看。
# ============================================================================

# 定位项目根（本脚本在 scripts/setup/ 下，往上两级）
HERE="$(cd "$(dirname "$0")" && pwd)"
PROJ="$(cd "$HERE/../.." && pwd)"

# 模式：默认按主机检查，带 --pi 则按树莓派检查
MODE="host"
[ "${1:-}" = "--pi" ] && MODE="pi"

# 三个计数器。WARNS 是数组，用来在最后统一列出「需要留意但不阻塞」的项。
PASS=0; FAIL=0; WARNS=()

# 输出与计数的四个小函数。
# 这里刻意**不**用函数名 head/tail 之类的系统命令名——
# 之前把分节函数命名为 head，结果把系统的 head -1 覆盖了，
# 版本号抓出来是「── -1 ──」，排查了好一会儿。
ok()   { printf '  [ OK ] %s\n' "$1"; PASS=$((PASS+1)); }
bad()  { printf '  [FAIL] %s\n' "$1"; FAIL=$((FAIL+1)); }
warn() { printf '  [WARN] %s\n' "$1"; WARNS+=("$1"); }
section() { printf '\n── %s ─────────────────────────────────────\n' "$1"; }

echo "============================================================"
echo " 项目环境自检（$MODE）"
echo " 项目目录: $PROJ"
echo "============================================================"

# ── 系统与工具链 ────────────────────────────────────────────────────────────
section "系统与 ROS 2"

# . /etc/os-release 会设置 $PRETTY_NAME 等变量；放在子 shell 里执行，
# 不污染当前脚本的环境。&& echo 表示「读取成功才输出」。
v=$(. /etc/os-release 2>/dev/null && echo "$PRETTY_NAME")
# case 的通配符匹配比 [ ... = ... ] 更适合「包含某段文字」的判断
case "$v" in
    *24.04*) ok "系统 $v" ;;
    *)       warn "系统是 $v（推荐 Ubuntu 24.04，其他版本 ROS 包可能不匹配）" ;;
esac

[ -f /opt/ros/jazzy/setup.bash ] && ok "ROS 2 Jazzy 已安装" \
    || bad "找不到 /opt/ros/jazzy（见 docs/环境配置清单.md 的安装步骤）"

# 三个构建工具，缺一个都编不了。
# command -v 是 POSIX 推荐的「命令是否存在」判断方式（比 which 可靠）。
for c in cmake g++ colcon; do
    if ! command -v "$c" > /dev/null 2>&1; then
        bad "缺少 $c"
        continue     # 缺了就跳过版本检查，别输出两条失败
    fi
    ver=$("$c" --version 2> /dev/null | head -1)
    ok "${ver:-$c 可用}"   # ${var:-默认值}：命令没输出时退回「xxx 可用」
done

# pkg-config --exists：查的是「开发包」（头文件+链接参数）而不是运行时库。
# 只装 libopencv4.6（runtime）时这条会失败，这正是我们想发现的：
# 没有头文件就编不过 #include <opencv2/...>
if pkg-config --exists opencv4 2> /dev/null; then
    ok "OpenCV $(pkg-config --modversion opencv4)（含开发头文件）"
else
    bad "缺少 OpenCV 开发包：sudo apt install libopencv-dev"
fi

# ── 编译产物 ────────────────────────────────────────────────────────────────
# 检查 install/ 里实际生成的可执行文件，而不是只看「有没有 install 目录」：
# 目录存在但里面是空的（编译失败过）是最常见的假阳性。
section "工程编译产物"

if [ -f "$PROJ/ros2_ws/install/setup.bash" ]; then
    ok "ros2_ws 已编译"
    if [ "$MODE" = "pi" ]; then
        [ -x "$PROJ/ros2_ws/install/vision_cam/lib/vision_cam/cam_node" ] \
            && ok "cam_node 存在" \
            || bad "cam_node 未编译（colcon build --packages-select vision_cam）"
    else
        [ -x "$PROJ/ros2_ws/install/vision_detect/lib/vision_detect/detect_node" ] \
            && ok "detect_node 存在" \
            || bad "detect_node 未编译（colcon build --packages-select vision_detect）"
        # 探针只是可选工具，没编也只算警告，不影响主链路
        [ -x "$PROJ/ros2_ws/install/vision_probe/lib/vision_probe/probe_node" ] \
            && ok "probe_node 存在" \
            || warn "probe_node 未编译（可选，仅用于测链路）"
    fi
else
    bad "ros2_ws 尚未编译：cd ros2_ws && colcon build"
fi

# ── 配置与网络 ──────────────────────────────────────────────────────────────
section "配置与网络"

[ -f "$PROJ/config/wire.xml" ] \
    && ok "DDS 配置 config/wire.xml 就位" \
    || warn "缺少 config/wire.xml（deploy.sh 会放好；纯 WiFi 传输时可以不设）"

# ip -4 -o addr：只看 IPv4、每行一条（one-line）。
# grep -q 只要匹配到就返回 0，不打印内容。
# 有 192.168.10.x 说明网线直连配好了；没有也能跑，只是 WiFi 下帧间隔更抖。
if ip -4 -o addr show scope global 2> /dev/null | grep -q '192\.168\.10\.'; then
    ok "有线直连地址：$(ip -4 -o addr show scope global | awk '/192\.168\.10\./ {print $2" "$4}' | head -1)"
else
    warn "没有 192.168.10.x 地址（未做网线直连；纯 WiFi 也能跑，但帧间隔更抖）"
fi

# ── 推理依赖（仅主机）──────────────────────────────────────────────────────
section "推理依赖（仅主机）"

if [ "$MODE" = "pi" ]; then
    echo "  树莓派不跑推理，跳过。"
else
    # 解释器路径可用 VISION_PYTHON 覆盖（venv 建在别处时用）
    PY="${VISION_PYTHON:-$HOME/venv/bin/python3}"
    if [ -x "$PY" ]; then
        ok "Python 解释器 $PY"

        # 一次性检查 7 个模块能否 import。
        # 为什么要套两层 bash -c：
        #   ① rclpy 只有在 source 过 ROS 之后才在 PYTHONPATH 里，
        #      所以必须先 source /opt/ros/jazzy/setup.bash；
        #   ② 用 heredoc 把 Python 代码喂给解释器，避免写临时文件。
        # 输出约定：把「导入失败」的模块名逐个打印出来，成功则什么都不输出。
        missing=$(bash -c "source /opt/ros/jazzy/setup.bash 2>/dev/null; '$PY' - <<'PYEOF'
import importlib
for m in ('numpy', 'cv2', 'torch', 'ultralytics', 'fastapi', 'uvicorn', 'rclpy'):
    try:
        importlib.import_module(m)
    except Exception:
        print(m)
PYEOF
" 2> /dev/null)
        if [ -z "$missing" ]; then
            ok "numpy / cv2 / torch / ultralytics / fastapi / uvicorn / rclpy 均可导入"
        else
            bad "以下模块导入失败：$(echo $missing | tr '\n' ' ')"
        fi

        # numpy 必须是 1.x：cv2 和 torch 都是按 1.x 的 C-API 编译的，
        # 升到 2.x 后 import cv2 会报 "_ARRAY_API not found"。
        # 这是本项目踩过最隐蔽的坑（装 onnx 时被自动升上去的）。
        nv=$(bash -c "source /opt/ros/jazzy/setup.bash 2>/dev/null; '$PY' -c 'import numpy; print(numpy.__version__)'" 2> /dev/null)
        case "$nv" in
            1.*) ok "numpy $nv（必须锁在 1.x）" ;;
            *)   bad "numpy 版本是 $nv，必须是 1.x（cv2/torch 按 1.x 的 C-API 编译）" ;;
        esac
    else
        bad "找不到 $PY（用 VISION_PYTHON 指定；装法见 README）"
    fi

    if [ -f "$HOME/yolov8n.pt" ]; then
        ok "模型权重 ~/yolov8n.pt（$(du -h "$HOME/yolov8n.pt" | cut -f1)）"
    else
        warn "缺少 ~/yolov8n.pt：bash scripts/host/fetch_model.sh"
    fi
fi

# ── 摄像头（仅树莓派）──────────────────────────────────────────────────────
section "摄像头（仅树莓派）"

if [ "$MODE" = "pi" ]; then
    if [ -e /dev/video0 ]; then
        ok "设备 /dev/video0 存在"

        # grep -qw：整词匹配 video，避免匹配到 video1x 之类
        id -nG 2> /dev/null | grep -qw video && ok "当前用户在 video 组" \
            || bad "不在 video 组：sudo usermod -aG video \$USER 然后重新登录"

        if command -v v4l2-ctl > /dev/null 2>&1; then
            ok "v4l2-ctl 已安装"
            # 本项目用 YUYV（MJPG 在这个模组上只有 10fps）。
            # 换摄像头后这条警告就是在提示「cam.yaml 的 fourcc 要改」。
            v4l2-ctl -d /dev/video0 --list-formats-ext 2> /dev/null | grep -q YUYV \
                && ok "支持 YUYV 格式" \
                || warn "未检测到 YUYV，采集参数里的 fourcc 需要改"
        else
            warn "缺 v4l2-ctl：sudo apt install v4l-utils"
        fi

        # throttled=0x0 表示从未欠压/降频。Pi 5 用普通 5V/3A 电源就会出问题，
        # 表现为 USB 口限流、摄像头随机掉线，但表面上看不出来。
        if command -v vcgencmd > /dev/null 2>&1; then
            t=$(vcgencmd get_throttled)
            case "$t" in
                *throttled=0x0*) ok "供电正常（$t）" ;;
                *) warn "供电/降频告警：$t（建议用官方 27W 电源）" ;;
            esac
        fi
    else
        bad "没有 /dev/video0（摄像头未插好或未上电）"
    fi
fi

# ── 汇总 ────────────────────────────────────────────────────────────────────
echo
echo "============================================================"
# ${#WARNS[@]} 取数组长度
printf " 汇总：通过 %d 项 ｜ 失败 %d 项 ｜ 警告 %d 项\n" "$PASS" "$FAIL" "${#WARNS[@]}"
echo "============================================================"

[ "$FAIL" -eq 0 ] && echo " 硬性检查全部通过。" || echo " 有 $FAIL 项未通过，先解决它们再启动。"

if [ "${#WARNS[@]}" -gt 0 ]; then
    echo
    echo " 需要留意："
    for w in "${WARNS[@]}"; do echo "   - $w"; done
fi

# 用失败项数作为退出码：调用方可以 `if bash verify_env.sh; then ...` 直接判断
exit "$FAIL"
