#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""IWR6843 RD 谱的标准链路参考实现（与 src_lite/Iwr6843RdWorker.cpp 逐格对照）。

链路（除此之外不做任何处理）：

  1. 快时间（ADC 采样）维度加 Hann 窗
  2. 快时间维 rangeFFT
  3. 脉冲维均值 MTI（--no-mti 可关）
  4. 脉冲（chirp）维度加 Hann 窗
  5. 慢时间维补零到 2×loops（64→128）后 dopplerFFT
  6. 多普勒维 fftshift（零速移到中间第 loops 行）
  7. 所有虚拟通道（TX×RX）的功率非相干累加

不做去直流、不做多普勒插值、不置 guard、不做时域平滑 —— 这些都会改变 RD 谱
本身的形状。补零只加密频率采样，不延长观测时长，最大不模糊速度不变。

用法：
    python tools/rd_reference.py captures/capture_2026-11-16_15-00-38 [--frame 0]
    python tools/rd_reference.py <dir> --frames 5        # 看前 5 帧峰值随时间的走向
"""

import argparse
import json
import os
import sys

import numpy as np

FRAME_BYTES = 393216


def resolve_session(d):
    """定位会话里的 ADC 文件与元数据，返回 (bin 路径, meta dict)。

    同时兼容两种目录结构：
      新：<会话>/ti.bin + ti_metadata.json（四路各存一个文件，四路同级）
      旧：<会话>/iwr6843_adc.bin + metadata.json（可能还在 iwr6843/ 子目录下）
    早期采集的数据没有重录，分析脚本得能直接读，否则每次都要先转一遍。
    """
    for base, binname, metaname in (
            (d, "ti.bin", "ti_metadata.json"),
            (d, "iwr6843_adc.bin", "metadata.json"),
            (os.path.join(d, "iwr6843"), "iwr6843_adc.bin", "metadata.json")):
        path = os.path.join(base, binname)
        if not os.path.exists(path):
            continue
        meta = {}
        mpath = os.path.join(base, metaname)
        if os.path.exists(mpath):
            with open(mpath, "r", encoding="utf-8") as f:
                meta = json.load(f)
        return path, meta
    raise FileNotFoundError("在 %s 下找不到 ti.bin（或旧的 iwr6843_adc.bin）" % d)


def read_frame(fp, frame_index, n, rx, chirps):
    """读一帧，返回 (chirps, rx, n) 复数组，Q 已取反。"""
    fp.seek(frame_index * FRAME_BYTES)
    raw = np.fromfile(fp, dtype="<i2", count=FRAME_BYTES // 2)
    # 8 B 一组 = I0 I1 Q0 Q1；两组拼成一个 4 通道条带
    g = raw.reshape(-1, 4)              # (N/4, 4) = (I0 I1 Q0 Q1)
    iq = np.empty((g.shape[0], 2), dtype=np.complex64)
    iq[:, 0] = g[:, 0] + 1j * (-g[:, 2])   # 硬件 Q 符号相反
    iq[:, 1] = g[:, 1] + 1j * (-g[:, 3])
    cube = iq.reshape(chirps, rx, n)       # 样本排列：chirp -> RX -> sample
    return cube


def hann(n):
    """周期 Hann：0.5 - 0.5·cos(2πi/N)。

    和 np.hanning(N) 不是同一个东西（那是对称窗 0.5-0.5·cos(2πi/(N-1))）。
    FFT 场景要用周期窗，且必须与 Iwr6843RdWorker 里的窗完全一致，否则
    近距强泄漏的裙边会差到 20 dB 以上，逐格比对就对不上了（实测）。
    """
    return (0.5 - 0.5 * np.cos(2.0 * np.pi * np.arange(n) / n)).astype(np.float32)


def rd_of_frame(cube, loops, tx, mti=True):
    """按标准链路算 (range, doppler) 功率图，返回 (n, 2*loops)。"""
    chirps, rx, n = cube.shape
    dbins = 2 * loops                              # 速度维补零到 2×loops
    wf = hann(n)                                   # 1. 快时间窗
    x = cube * wf[None, None, :]
    x = np.fft.fft(x, axis=2)                      # 2. rangeFFT（128 点，不补零）

    ws = hann(loops)                               # 4. 脉冲维窗（补零段不加窗）
    # 每个 TX 各自一条慢时间序列：chirp 序 c = k*tx + t
    acc = np.zeros((n, dbins), dtype=np.float64)
    for t in range(tx):
        slow = x[t::tx, :, :][:loops]              # (loops, rx, n)
        if mti:                                    # 3. 脉冲维均值 MTI（加窗之前）
            slow = slow - np.mean(slow, axis=0, keepdims=True)
        slow = slow * ws[:, None, None]            # 4. 脉冲维窗
        dop = np.fft.fft(slow, n=dbins, axis=0)    # 5. dopplerFFT（补零到 2×loops）
        dop = np.fft.fftshift(dop, axes=0)         # 6. fftshift（零速在第 loops 行）
        acc += np.sum(np.abs(dop) ** 2, axis=1).T   # 7. 通道非相干累加 → (range, doppler)
    return acc


def peak_of(acc):
    idx = int(np.argmax(acc))
    rb, db = np.unravel_index(idx, acc.shape)
    floor = float(np.median(acc))
    snr = 10.0 * np.log10(max(acc[rb, db], 1e-30) / max(floor, 1e-30))
    return int(rb), int(db), float(snr)


def compare(path, acc):
    """把 C++ 导出的 dB 矩阵与本脚本的 dB 矩阵逐格比对。"""
    with open(path, "rb") as f:
        head = np.fromfile(f, dtype="<i4", count=2)
        n, loops = int(head[0]), int(head[1])
        got = np.fromfile(f, dtype="<f4", count=n * loops).reshape(n, loops)
    ref = 10.0 * np.log10(acc / max(float(np.median(acc)), 1e-30))
    if got.shape != ref.shape:
        print("  比对失败：形状 %s vs %s" % (got.shape, ref.shape))
        return
    diff = np.abs(got - ref)
    print("  逐格比对 %s：形状 %s  最大差 %.4f dB  平均差 %.5f dB  >0.1dB 的格子 %d/%d"
          % (path, got.shape, diff.max(), diff.mean(),
             int((diff > 0.1).sum()), diff.size))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("session")
    ap.add_argument("--frame", type=int, default=0)
    ap.add_argument("--frames", type=int, default=1)
    ap.add_argument("--dump", default="", help="把这一帧的功率图存成 .npy 便于与 C++ 对照")
    ap.add_argument("--compare", default="",
                    help="与 C++ 导出的 IWR_RD_RAW 文件逐格比对（float32, 头部 n,dbins）")
    ap.add_argument("--no-mti", action="store_true",
                    help="关掉脉冲维均值 MTI（程序默认做，只在对照时用）")
    args = ap.parse_args()

    try:
        path, meta = resolve_session(args.session)
    except FileNotFoundError as exc:
        print(exc, file=sys.stderr)
        return 1
    n = int(meta["numAdcSamples"])
    rx = int(meta["numRx"])
    tx = int(meta["numTx"])
    loops = int(meta["numLoops"])
    total = os.path.getsize(path) // FRAME_BYTES
    print("会话 %s  帧数 %d  n=%d rx=%d tx=%d loops=%d"
          % (os.path.basename(args.session), total, n, rx, tx, loops))

    with open(path, "rb") as fp:
        for k in range(args.frame, min(args.frame + args.frames, total)):
            cube = read_frame(fp, k, n, rx, loops * tx)
            acc = rd_of_frame(cube, loops, tx, mti=not args.no_mti)
            rb, db, snr = peak_of(acc)
            # 补零到 2×loops 后零速在第 loops 行，bin 间距 = 2*maxV/(2*loops)
            dbins = 2 * loops
            v = (db - loops) * (2.0 * float(meta["maxVelocityMps"]) / dbins)
            print("帧 %3d  峰值 range=%3d  doppler=%2d (零速=%d)  v=%+6.2f m/s  SNR=%5.1f dB"
                  % (k, rb, db, loops, v, snr))
            if args.dump and k == args.frame:
                np.save(args.dump, acc.astype(np.float32))
                print("  功率图已存 %s" % args.dump)
            if args.compare and k == args.frame:
                compare(args.compare, acc)
    return 0


if __name__ == "__main__":
    sys.exit(main())
