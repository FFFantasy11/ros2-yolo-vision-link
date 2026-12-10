#!/usr/bin/env python3
"""逐帧性能统计：连上网页的 WebSocket，记录每一帧的到达时刻与耗时，最后打分位数。

在主机上跑（系统 python3 即可，只用标准库）：
    python3 ws_stats.py [host] [port] [秒数]
    python3 ws_stats.py 127.0.0.1 8000 60

它回答的是「每一帧到底花了多久、抖不抖」：

  到达间隔   浏览器这一侧相邻两帧的时间差 —— 用户能看到的"流不流畅"
  推理       header 里的 infer_ms，服务端 model.predict 的墙钟耗时
  端到端     header 里的 lat_ms，采集时刻 → 服务端出包完成
  帧大小     JPEG 字节数，除以间隔就是带宽

【为什么用它而不是 vision_probe 做基准】
  探针是另一个进程、另一套订阅。主机 CPU 被推理吃满时，探针自己的接收线程会被
  调度挤开，KEEP_LAST(1) 直接丢帧，于是它报的 fps 偏低（实测 45 秒只记到 494~582
  帧，同期网页侧 60 秒一帧不少地收到 1196 帧）。测"用户实际收到什么"必须站在这条
  真实链路上，而不是另起一个旁观者。

【为什么不用 websockets 库】
  跟 ws_check.py 同一个理由：主机系统 Python 没装它，而这是排障工具，
  要在"什么都没装"的机器上也能跑。协议细节见 ws_check.py 的注释。

【两处刻意的设计】
  1. 先记时刻再解析：t 取在 recv 返回的那一刻，之后才做 JSON 解析。
     解析本身要几十微秒，算进间隔里会让抖动虚高。
  2. 文本帧只计数不统计：摄像头断流后服务端会改发纯文本姿态帧，
     那不是图像帧，混进来会把间隔分布带偏。
"""
import base64
import json
import os
import socket
import statistics
import struct
import sys
import time

HOST = sys.argv[1] if len(sys.argv) > 1 else "127.0.0.1"
PORT = int(sys.argv[2]) if len(sys.argv) > 2 else 8000
SECONDS = float(sys.argv[3]) if len(sys.argv) > 3 else 60.0

GUID = "258EAFA5-E914-47DA-95CA-C5AB0DC85B11"


def q(vals, p):
    """分位数。实时系统看 p95/p99，不看均值——均值会被个别极端值抹平。"""
    if not vals:
        return float("nan")
    a = sorted(vals)
    return a[min(len(a) - 1, int(round(p / 100.0 * (len(a) - 1))))]


class Conn:
    """最小 WebSocket 客户端：握手 + 按帧读。读法理由见 ws_check.py。"""

    def __init__(self, host, port):
        self.s = socket.create_connection((host, port), timeout=10)
        self.buf = b""

    def handshake(self):
        key = base64.b64encode(os.urandom(16)).decode()
        self.s.sendall((
            f"GET /ws HTTP/1.1\r\nHost: {HOST}:{PORT}\r\nUpgrade: websocket\r\n"
            f"Connection: Upgrade\r\nSec-WebSocket-Key: {key}\r\n"
            f"Sec-WebSocket-Version: 13\r\n\r\n"
        ).encode())
        while b"\r\n\r\n" not in self.buf:
            chunk = self.s.recv(65536)
            if not chunk:
                raise RuntimeError("握手阶段连接被关闭")
            self.buf += chunk
        head, _, self.buf = self.buf.partition(b"\r\n\r\n")
        return head.decode(errors="replace").split("\r\n")[0]

    def read_exact(self, n):
        while len(self.buf) < n:
            chunk = self.s.recv(65536)
            if not chunk:
                raise RuntimeError("连接被关闭")
            self.buf += chunk
        out, self.buf = self.buf[:n], self.buf[n:]
        return out

    def send_pong(self, payload):
        """回 pong。客户端发的帧必须带掩码（RFC 6455），服务端发的不能带。"""
        mask = os.urandom(4)
        body = bytes(b ^ mask[i % 4] for i, b in enumerate(payload))
        self.s.sendall(b"\x8a" + bytes([0x80 | len(payload)]) + mask + body)

    def recv_frame(self):
        """返回 (opcode, 负载字节)。组帧方式见 RFC 6455：长度有 7 位 / 16 位 / 64 位三种。"""
        b1 = self.read_exact(2)
        op = b1[0] & 0x0F
        ln = b1[1] & 0x7F
        if ln == 126:
            ln = struct.unpack(">H", self.read_exact(2))[0]
        elif ln == 127:
            ln = struct.unpack(">Q", self.read_exact(8))[0]
        return op, self.read_exact(ln)


# WebSocket 操作码：0x1 文本、0x2 二进制、0x8 关闭、0x9 ping、0xa pong
OP_TEXT, OP_BIN, OP_CLOSE, OP_PING = 0x1, 0x2, 0x8, 0x9


def main():
    c = Conn(HOST, PORT)
    print("握手:", c.handshake())

    rows = []
    n_text = 0
    t_end = time.monotonic() + SECONDS
    while time.monotonic() < t_end:
        try:
            op, payload = c.recv_frame()
        except (socket.timeout, RuntimeError):
            break
        t = time.monotonic()        # ← 时刻取在这里，解析之前
        if op == OP_PING:
            # uvicorn 默认 20 秒发一次 ping。不回 pong 会被判为死连接踢掉，
            # 而且 ping 的负载不是我们的协议格式，混进解析会直接抛 JSON 错。
            c.send_pong(payload)
            continue
        if op == OP_CLOSE:
            break
        if op == OP_TEXT:           # 断流兜底的纯姿态帧，不是图像，别混进间隔统计
            n_text += 1
            continue
        if op != OP_BIN:
            continue
        hlen = struct.unpack("<I", payload[:4])[0]
        hdr = json.loads(payload[4:4 + hlen].decode())
        rows.append({
            "t": t,
            "jpeg": len(payload) - 4 - hlen,
            "infer": hdr.get("infer_ms", 0.0),
            "lat": hdr.get("lat_ms", 0.0),
            "ndet": len(hdr.get("dets", [])),
        })
    c.s.close()

    if len(rows) < 2:
        print(f"只收到 {len(rows)} 帧（文本帧 {n_text} 条）。先确认树莓派在出流、网页能打开。")
        return 1

    span = rows[-1]["t"] - rows[0]["t"]
    gaps = [(rows[i]["t"] - rows[i - 1]["t"]) * 1000 for i in range(1, len(rows))]
    infer = [r["infer"] for r in rows]
    lat = [r["lat"] for r in rows]
    size = [r["jpeg"] for r in rows]

    print()
    print(f"帧数 {len(rows)}  时长 {span:.1f}s  帧率 {len(rows) / span:.2f} fps  文本帧 {n_text}")
    print(f"带宽 {sum(size) * 8 / span / 1e6:.1f} Mbps   平均帧大小 {statistics.mean(size) / 1024:.1f} KB")
    print()
    print("到达间隔 ms   p50 %.1f  p95 %.1f  p99 %.1f  max %.1f"
          % (q(gaps, 50), q(gaps, 95), q(gaps, 99), max(gaps)))
    print("推理耗时 ms   p50 %.1f  p95 %.1f  p99 %.1f  max %.1f"
          % (q(infer, 50), q(infer, 95), q(infer, 99), max(infer)))
    print("端到端   ms   p50 %.1f  p95 %.1f  p99 %.1f  min %.1f"
          % (q(lat, 50), q(lat, 95), q(lat, 99), min(lat)))
    # 同一帧上做减法，得到"除推理之外的固定开销"（采集+编码+网络+解码+回编码+调度）。
    # 关键是同一帧：拿两列各自的 p50 相减会得到错的值。
    over = [r["lat"] - r["infer"] for r in rows]
    print("固定开销 ms   p50 %.1f  p95 %.1f  min %.1f  （端到端 − 推理，同帧）"
          % (q(over, 50), q(over, 95), min(over)))

    # 卡顿单独列：一次 200ms 的停顿比帧率掉 2fps 更影响观感，平均值看不出来
    stalls = [(round(rows[i]["t"] - rows[0]["t"], 1), round(g))
              for i, g in enumerate(gaps) if g > 100]
    print(f"超过 100ms 的间隔  {len(stalls)} 次  {stalls[:10]}")

    # 前 10 帧明细：给文档留一份可核对的原始样本
    print()
    print("前 10 帧明细：")
    print("  序号  间隔ms  推理ms  端到端ms  大小KB  框数")
    for i in range(min(10, len(rows))):
        gap = 0.0 if i == 0 else (rows[i]["t"] - rows[i - 1]["t"]) * 1000
        r = rows[i]
        print("  %4d  %6.1f  %6.1f  %8.1f  %6.1f  %4d"
              % (i + 1, gap, r["infer"], r["lat"], r["jpeg"] / 1024, r["ndet"]))
    return 0


if __name__ == "__main__":
    sys.exit(main())
