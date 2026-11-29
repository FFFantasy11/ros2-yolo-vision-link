#!/usr/bin/env python3
"""WebSocket 链路自检（纯标准库，不依赖任何第三方包）。

在主机上跑：
    python3 ws_check.py [host] [port] [帧数]

它做三件事：
  1. 校验握手：用 hashlib 独立算出 Sec-WebSocket-Accept，和服务器返回的比对。
     这一条最能说明问题——Accept 由「客户端随机 key + 固定 GUID」做 SHA1 再
     base64 得到，如果服务端（手写实现）算错了，任何浏览器都连不上，
     但只看浏览器报错是看不出原因的。
  2. 收 N 帧，校验二进制协议 [4B 长度][JSON 头][JPEG]，
     并检查 JPEG 的 SOI/EOI 标记是否完整（FF D8 开头、FF D9 结尾）。
  3. 打印每帧的 fps / infer_ms / lat_ms 和检测框数量。

为什么不用 websockets 库：主机上的系统 Python 没装它，而本项目要在
「什么都没装」的机器上也能自检，所以只用标准库实现最小客户端。
"""
import base64
import hashlib
import json
import os
import socket
import struct
import sys
import time

# 命令行参数：全部可选，默认连本机 8000 端口收 3 帧
HOST = sys.argv[1] if len(sys.argv) > 1 else "127.0.0.1"
PORT = int(sys.argv[2]) if len(sys.argv) > 2 else 8000
NFRAMES = int(sys.argv[3]) if len(sys.argv) > 3 else 3

# WebSocket 协议规定的固定字符串（RFC 6455），握手校验算法要用
GUID = "258EAFA5-E914-47DA-95CA-C5AB0DC85B11"


class Conn:
    """带缓冲的 TCP 连接。

    为什么要自己维护 self.buf：
        socket.recv(n) 不保证一次返回 n 个字节，可能只拿到半截。
        WebSocket 帧是「先读 2 字节头、再按头里的长度读负载」的两段式读取，
        如果第一段多读了几个字节（属于下一帧的），丢掉就会错位。
        所以统一「尽量多读进缓冲区，需要多少取多少」，简单又不会出错。
    """

    def __init__(self, host, port):
        # timeout=10：连不上或对端卡住时不要无限等
        self.s = socket.create_connection((host, port), timeout=10)
        self.buf = b""

    def send(self, data):
        # sendall 会保证全部发出（send 可能只发一部分）
        self.s.sendall(data)

    def read_exact(self, n):
        """精确读 n 个字节，不够就继续 recv 直到凑够。"""
        while len(self.buf) < n:
            chunk = self.s.recv(65536)
            if not chunk:               # 对端关闭连接
                raise RuntimeError("连接被关闭")
            self.buf += chunk
        out, self.buf = self.buf[:n], self.buf[n:]
        return out

    def read_until(self, marker):
        """读到出现 marker 为止（含 marker）。用于读 HTTP 响应头，以 \\r\\n\\r\\n 结尾。"""
        while marker not in self.buf:
            chunk = self.s.recv(65536)
            if not chunk:
                raise RuntimeError("连接被关闭")
            self.buf += chunk
        # partition 按 marker 切成「前 / marker / 后」，正好把剩余数据留在缓冲区
        out, _, self.buf = self.buf.partition(marker)
        return out + marker

    def close(self):
        self.s.close()


def main():
    # ---- ① 握手 ------------------------------------------------------------
    # 客户端随机生成 16 字节，base64 后作为 Sec-WebSocket-Key 发出去
    key = base64.b64encode(os.urandom(16)).decode()

    # 按 RFC 6455 自己算一遍期望的 Accept：
    #   base64( sha1( key + GUID ) )
    expect = base64.b64encode(hashlib.sha1((key + GUID).encode()).digest()).decode()

    c = Conn(HOST, PORT)

    # 这就是 WebSocket 握手请求：一个普通的 HTTP GET，带三个 Upgrade 头。
    # 注意每个换行都是 \r\n（HTTP 协议要求），最后要有一个空行结束头部。
    c.send((
        f"GET /ws HTTP/1.1\r\nHost: {HOST}:{PORT}\r\nUpgrade: websocket\r\n"
        f"Connection: Upgrade\r\nSec-WebSocket-Key: {key}\r\n"
        f"Sec-WebSocket-Version: 13\r\n\r\n"
    ).encode())

    # 读完整个响应头（到空行），再逐行找 Sec-WebSocket-Accept
    head = c.read_until(b"\r\n\r\n").decode(errors="replace")
    first = head.split("\r\n")[0]        # 形如 "HTTP/1.1 101 Switching Protocols"
    print("握手:", first)

    accept = ""
    for line in head.split("\r\n"):
        if line.lower().startswith("sec-websocket-accept:"):
            accept = line.split(":", 1)[1].strip()

    print("Accept 校验:", "通过" if accept == expect else f"失败 (期望 {expect} 得到 {accept})")
    if accept != expect:
        return 1

    # ---- ② 收帧并校验 -------------------------------------------------------
    # 服务端每帧推一张图：一个 WebSocket 二进制帧，负载是
    #   [4 字节小端 header 长度][JSON header][JPEG 本体]
    for i in range(NFRAMES):
        # WebSocket 帧头最少 2 字节：
        b1 = c.read_exact(2)
        op = b1[0] & 0x0F      # 低 4 位是操作码：0x1=文本 0x2=二进制 0x8=关闭
        ln = b1[1] & 0x7F      # 低 7 位是负载长度；最高位是掩码标志（服务端不发掩码）

        # 长度有三种编码（RFC 6455 的节省设计）：
        #   <126  直接就是长度
        #   =126  后面跟 2 字节无符号整数（网络字节序，故用 >H）
        #   =127  后面跟 8 字节无符号整数（>Q）
        if ln == 126:
            ln = struct.unpack(">H", c.read_exact(2))[0]
        elif ln == 127:
            ln = struct.unpack(">Q", c.read_exact(8))[0]

        payload = c.read_exact(ln)

        # 拆自定义协议：前 4 字节是 header 长度（小端 <I，因为服务端是 x86/aarch64）
        hlen = struct.unpack("<I", payload[:4])[0]
        meta = json.loads(payload[4:4 + hlen].decode())
        jpeg = payload[4 + hlen:]

        # JPEG 的头两个字节是 SOI（FF D8），最后两个是 EOI（FF D9）。
        # 这两个都在，说明整张图没被截断——这正是「分片传输」最容易出错的地方。
        ok_jpeg = jpeg[:2] == b"\xff\xd8" and jpeg[-2:] == b"\xff\xd9"
        names = [d["name"] for d in meta["dets"]]

        print(
            f"帧{i + 1}: op=0x{op:x} 长度={len(payload)} 头部={hlen}B "
            f"{meta['w']}x{meta['h']} 框={len(meta['dets'])}{names if names else ''} "
            f"fps={meta['fps']} 推理={meta['infer_ms']}ms 延迟={meta['lat_ms']}ms "
            f"JPEG完整={'是' if ok_jpeg else '否'}"
        )

        if not ok_jpeg:
            # 不完整时打印首尾字节，便于判断是「收到半截」还是「服务端就没编码完」
            print("  JPEG 不完整，帧头:", jpeg[:8].hex(), "帧尾:", jpeg[-8:].hex())
            return 1

        time.sleep(0.2)   # 20fps 下每帧 50ms，隔 200ms 取一帧足够，也避免缓冲区堆积

    c.close()
    print("全部通过")
    return 0


if __name__ == "__main__":
    # 用 sys.exit 把返回值当进程退出码，方便脚本里 if 判断
    sys.exit(main())
