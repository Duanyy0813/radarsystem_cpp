#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""把已落盘的 iwr6843_adc.bin 按 DCA1000 的线上格式重放一遍。

为什么需要它：真机调试时，"哪一帧算出来的谱不对"这种事没法重来 —— 雷达已经
停了、现场已经变了。把录下来的原始 ADC 按 DCA 包格式重新灌进 UDP，上位机的
「组帧 -> 对齐 -> RD -> 落盘」整条链路就跑的是同一批数据，可以反复比对算法改动
（比如去掉 MTI 之后静止目标该出现在中间行、峰值判定该不该报目标）。

包格式与 fake_dca.py 一致（交接文档 4.2）：
    偏移 0   4 B  包序号 seq（uint32 小端，全局递增）
    偏移 4   6 B  字节计数（上位机不读，写 0）
    偏移 10  1456 B 原始 ADC 负载

用法：
    python replay_dca.py captures/capture_xxx            # 直接给会话目录
    python replay_dca.py captures/capture_xxx/ti.bin [--fps 20] [--frames 30]
    python replay_dca.py <bin> --frames 0                # 0 = 全部
"""

import argparse
import os
import socket
import struct
import sys
import time

FRAME_BYTES = 393216
PAYLOAD = 1456
HEADER = 10
DCA_DATA = ("192.168.33.30", 4098)


def find_bin(target):
    """参数既可以是 ti.bin 本身，也可以是会话目录（自动找 ti.bin / 旧的 iwr6843_adc.bin）。"""
    if os.path.isfile(target):
        return target
    for base, name in ((target, "ti.bin"), (target, "iwr6843_adc.bin"),
                       (os.path.join(target, "iwr6843"), "iwr6843_adc.bin")):
        path = os.path.join(base, name)
        if os.path.isfile(path):
            return path
    return target


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("bin", help="ti.bin 或会话目录")
    ap.add_argument("--fps", type=float, default=20.0)
    ap.add_argument("--frames", type=int, default=0, help="0 = 全部")
    ap.add_argument("--loop", action="store_true", help="发完循环重发，直到 Ctrl-C")
    ap.add_argument("--host", default=DCA_DATA[0])
    ap.add_argument("--port", type=int, default=DCA_DATA[1])
    args = ap.parse_args()
    args.bin = find_bin(args.bin)

    size = os.path.getsize(args.bin)
    total = size // FRAME_BYTES
    if total == 0:
        print(f"文件不足一帧：{size} 字节（每帧 {FRAME_BYTES}）", file=sys.stderr)
        return 2
    want = total if args.frames <= 0 else min(args.frames, total)
    print(f"{args.bin}: {size} 字节 = {total} 帧，发送 {want} 帧 @ {args.fps:g} fps")

    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_SNDBUF, 4 * 1024 * 1024)
    seq = 0
    sent = 0
    t0 = time.time()
    try:
        while True:
            with open(args.bin, "rb") as f:
                for fi in range(want):
                    frame = f.read(FRAME_BYTES)
                    if len(frame) < FRAME_BYTES:
                        break
                    t_frame = t0 + sent / args.fps
                    # 一帧 = 270 个包（最后一个包只有 96 字节负载）
                    for off in range(0, FRAME_BYTES, PAYLOAD):
                        chunk = frame[off:off + PAYLOAD]
                        sock.sendto(struct.pack("<I", seq & 0xFFFFFFFF) + b"\x00" * 6
                                    + chunk, (args.host, args.port))
                        seq += 1
                    sent += 1
                    if sent % 20 == 0:
                        print(f"  已发 {sent} 帧（{sent / max(time.time() - t0, 1e-9):.1f} fps）")
                    # 按帧节拍发送；落后了就不睡（别把时间越拖越远）
                    delay = t_frame - time.time()
                    if delay > 0:
                        time.sleep(delay)
                    if not args.loop and sent >= want:
                        break
            if not args.loop:
                break
    except KeyboardInterrupt:
        pass
    finally:
        sock.close()
    dt = time.time() - t0
    print(f"完成：{sent} 帧 / {sent * FRAME_BYTES / 1e6:.1f} MB，{sent / max(dt, 1e-9):.1f} fps，"
          f"包 {seq} 个")
    return 0


if __name__ == "__main__":
    sys.exit(main())
