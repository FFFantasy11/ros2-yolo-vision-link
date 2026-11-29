#!/bin/bash
# ============================================================================
# 下载 YOLOv8n 权重到 ~/yolov8n.pt（约 6 MB）
#
#   bash scripts/host/fetch_model.sh              # 默认下载到 ~/yolov8n.pt
#   bash scripts/host/fetch_model.sh /path/x.pt   # 指定位置
#
# 仓库里不放权重：二进制大文件不适合进 git（每次改动都会让仓库膨胀），
# 而且权重随时可以从官方 releases 重新下载。
# 直连 GitHub 慢或被墙时，脚本会自动改用镜像。
# ============================================================================

# 不用 set -e：下面要「一个源失败就换下一个」，-e 会让脚本在第一次失败时直接退出。
set -o pipefail

DEST="${1:-$HOME/yolov8n.pt}"

# 已存在就直接退出。为什么不校验完整性：真损坏了 ultralytics 加载时会自己报错，
# 提示里会让人删掉重下，比这里做复杂校验更简单。
if [ -f "$DEST" ]; then
    echo "已存在：$DEST（$(du -h "$DEST" | cut -f1)），不用重复下载"
    exit 0
fi

# 按顺序尝试。镜像放前面：国内直连 objects.githubusercontent.com 常年 0 字节。
URLS=(
    "https://ghproxy.net/https://github.com/ultralytics/assets/releases/download/v8.3.0/yolov8n.pt"
    "https://github.com/ultralytics/assets/releases/download/v8.3.0/yolov8n.pt"
)

for u in "${URLS[@]}"; do
    echo "下载：$u"

    # 先下到 .part 临时文件，校验通过才改名——
    # 这样中断时不会留下一个「看起来存在但其实是半截」的 .pt，
    # 那种文件会让下次运行误以为已下载完成。
    #   -f   HTTP 4xx/5xx 视为失败（不加的话会把错误页面当文件存下来）
    #   -L   跟随重定向（GitHub releases 会跳到对象存储）
    #   --connect-timeout / --max-time 分别限制连接和总时长
    if curl -fL --connect-timeout 10 --max-time 180 -o "$DEST.part" "$u"; then

        # .pt 文件其实是 zip 容器（内含权重和模型结构），所以开头两字节是 "PK"。
        # 用「大小 + 魔数」双条件校验，能挡住「下载到了 HTML 错误页」这种情况——
        # 错误页通常只有几 KB，且开头是 "<!" 而不是 "PK"。
        size=$(stat -c %s "$DEST.part" 2> /dev/null || echo 0)
        if [ "$size" -gt 5000000 ] && [ "$(head -c 2 "$DEST.part")" = "PK" ]; then
            mv "$DEST.part" "$DEST"
            echo "完成：$DEST（$(du -h "$DEST" | cut -f1)）"
            exit 0
        fi
        echo "  文件不完整（${size} 字节），换下一个源"
    else
        echo "  失败，换下一个源"
    fi
    rm -f "$DEST.part"
done

echo "全部源都失败了。可手动下载后放到 $DEST："
echo "  https://github.com/ultralytics/assets/releases"
exit 1
