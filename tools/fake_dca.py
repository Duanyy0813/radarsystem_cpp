#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""合成 DCA1000 数据流，用来在没有雷达/没有 DCA 的情况下验证 UDP 这条链路。

背景：IWR6843 的采集分两段完全独立的链路 —— 配置走 XDS110 的 CLI 串口，
数据走 DCA1000 的 UDP。CLI 侧一旦卡死（交接文档第 7 节的已知故障，只能断电
复位），整条链路就停在"配不上"这一步，UDP 侧根本无从验证。这个脚本直接按
DCA1000 的线上格式往 192.168.33.30:4098 灌包，让上位机的
「组帧 -> 流起点对齐 -> RD 谱 -> 落盘」这段逻辑可以在没有硬件时单独验证。

包的格式（交接文档 4.2）：

    偏移 0   4 B  包序号 seq（uint32 小端）
    偏移 4   6 B  累计字节数（本包负载之前的 ADC 字节，uint48 小端）
    偏移 10  1456 B 原始 ADC 负载
    合计 1466 B

负载里的样本必须是 TI 的 8 字节打包（I0 I1 Q0 Q1，不是 I0 Q0 I1 Q1），
否则距离谱会在 ±Fs/2 出现等幅镜像。

合成目标：0 号 chirp 起的所有样本都放一个「距离 rb、多普勒 db」的单音，
幅度拉满，噪声留一点，这样 RD 图上应该是干净的一个亮点。

用法：
    python fake_dca.py [--rb 60] [--db 6] [--fps 20] [--seconds 10]
"""

import argparse
import math
import random
import socket
import struct
import sys
import time

# 与 config/iwr6843_config.txt 保持一致（128 采样 × 64 脉冲 × 4RX × 3TX）
N = 128
LOOPS = 64
RX = 4
TX = 3
CHIRPS = LOOPS * TX
FRAME_BYTES = N * LOOPS * RX * TX * 4     # 393,216
PAYLOAD = 1456
DCA_DATA = ("192.168.33.30", 4098)


def build_frame(range_bin, doppler_bin, amplitude=12000.0, noise=40.0):
    """按 chirp -> RX -> sample 的顺序生成一帧原始 ADC 字节。

    噪声只影响 RD 的动态范围，不影响组帧：上位机靠 UDP 包头的累计字节数
    直接定位帧边界，不再依赖锐度猜起点。加一点噪声让 RD 图更接近真机，
    峰值/SNR 判定也有意义。
    """
    buf = bytearray(FRAME_BYTES)
    rnd = random.Random(12345)      # 固定种子：每次跑出来的图一致，便于比对

    def put_sample(sample_index, i_val, q_val):
        group = (sample_index >> 1) * 8
        lane = (sample_index & 1) * 2
        struct.pack_into("<h", buf, group + lane, i_val)
        struct.pack_into("<h", buf, group + 4 + lane, q_val)

    for c in range(CHIRPS):
        loop = c // TX                                    # 慢时间序号
        for r in range(RX):
            base = (c * RX + r) * N
            # 两个方向的相位：距离靠快时间，多普勒靠慢时间（每 loop 一圈）
            ph_range = 2.0 * math.pi * range_bin / N
            ph_dopp = 2.0 * math.pi * doppler_bin / LOOPS
            ph0 = ph_dopp * loop
            for k in range(N):
                ph = ph0 + ph_range * k
                # 注意 Q 取负号：真机 ADC 的 Q 与上位机约定相反（交接文档 4.3），
                # 上位机在快时间 FFT 之前会把 Q 取反。这里先按硬件的样子写反，
                # 才能验证上位机是否真的把符号摆正（否则距离/多普勒会镜像）。
                i_val = int(amplitude * math.cos(ph) + rnd.gauss(0.0, noise))
                q_val = int(-amplitude * math.sin(ph) + rnd.gauss(0.0, noise))
                put_sample(base + k, i_val, q_val)
    return bytes(buf)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--rb", type=int, default=60, help="合成目标的距离单元（0..127）")
    ap.add_argument("--db", type=int, default=6, help="合成目标的多普勒单元（0..63）")
    ap.add_argument("--fps", type=float, default=20.0, help="每秒帧数，与 frameCfg 的 50 ms 一致")
    ap.add_argument("--seconds", type=float, default=10.0, help="发多少秒")
    ap.add_argument("--noise", type=float, default=40.0,
                    help="噪声标准差（0 会让流起点对齐失去依据，别设 0）")
    ap.add_argument("--bind", default="192.168.33.30", help="源地址（必须是本机网卡 IP）")
    ap.add_argument("--drop", type=int, default=0,
                    help="每 N 个包故意少发 1 个（序号照跳，模拟丢包补零），0=不丢。"
                         "每帧约 270 包，--drop 270 基本每帧缺 1 个")
    args = ap.parse_args()

    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    try:
        sock.bind((args.bind, 0))
    except OSError as exc:
        print(f"绑定 {args.bind} 失败：{exc}（DCA1000 的网卡没配成这个 IP？）")
        return 1

    print(f"生成一帧合成数据（目标 距离单元 {args.rb} / 多普勒单元 {args.db}）…")
    frame = build_frame(args.rb, args.db, noise=args.noise)
    assert len(frame) == FRAME_BYTES

    seq = 0
    byte_count = 0   # 累计字节数：本包负载之前的 ADC 字节数（uint48 小端）
    dropped = 0
    period = 1.0 / args.fps
    start = time.time()
    next_at = start
    frames = 0
    while time.time() - start < args.seconds:
        for off in range(0, FRAME_BYTES, PAYLOAD):
            chunk = frame[off:off + PAYLOAD]
            if args.drop and seq % args.drop == 0:
                # 序号和字节计数都照跳：接收端从累计字节数的缺口算出丢了
                # 多少字节并补零，跟真机丢包的行为一致
                seq = (seq + 1) & 0xFFFFFFFF
                byte_count += len(chunk)
                dropped += 1
                continue
            header = (struct.pack("<I", seq)
                      + (byte_count & ((1 << 48) - 1)).to_bytes(6, "little"))
            sock.sendto(header + chunk, DCA_DATA)
            byte_count += len(chunk)
            seq = (seq + 1) & 0xFFFFFFFF
        frames += 1
        next_at += period
        delay = next_at - time.time()
        if delay > 0:
            time.sleep(delay)
    print(f"已发送 {frames} 帧 / {seq} 包（{frames * FRAME_BYTES / 1e6:.1f} MB）"
          + (f"，故意丢了 {dropped} 包" if dropped else ""))
    # 上位机把 Q 取反摆正之后，距离就在第 rb 列（正值方向），多普勒在慢时间
    # FFT 的第 db 个 bin；RD 速度维补零到 2×LOOPS 点，原 bin db 变成第 2*db 个
    # bin，fftshift 后零速在第 LOOPS 行，所以显示行 = (2*db + LOOPS) % (2*LOOPS)。
    # IWR_EXPECT_PEAK 直接照这个填。
    print(f"预期 RD 亮点：距离像素 {args.rb}，"
          f"多普勒行 {(2 * args.db + LOOPS) % (2 * LOOPS)}（零速在第 {LOOPS} 行）")
    return 0


if __name__ == "__main__":
    sys.exit(main())
