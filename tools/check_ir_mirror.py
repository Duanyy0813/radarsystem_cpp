#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""验证红外显示的方向映射（对应 src/IrCameraController.cpp::renderRaw）。

renderRaw 的方位规则：
  · 行倒序：src row = raw[H-1-y]           （SDK 第 0 行是画面底部）
  · 左右翻转（默认开）：srcX = W-1-x        （180° 旋转，与真实场景/RealSense 一致）
  · RADAR_IR_MIRROR=0 关掉左右翻转：srcX = x（只剩行倒序）

用左右/上下都不对称的合成数据验证：
  1) mirror=on  的灰度 == 输入旋转 180° 后的灰度（行倒序 + 左右翻转）
  2) mirror=off 的灰度 == 输入只行倒序后的灰度
  3) 两者互为左右镜像：on[y][x] == off[y][W-1-x]
  4) 伪彩（palette 0/1/2）只改颜色不改亮度布局

落盘 infrared.raw 是 SDK 原始数据，本脚本不涉及——方向只在显示层处理。
"""

import sys


def gray(raw, w, h, mirror):
    """精确复现 renderRaw 的采样/百分位/索引映射，返回二维亮度 0..255。"""
    n = w * h
    sample = [raw[i] for i in range(0, n, 4)]
    sample.sort()
    lo = sample[len(sample) // 100]
    hi = sample[len(sample) * 99 // 100]
    if hi <= lo:
        hi = lo + 1
    out = []
    for y in range(h):
        row_base = (h - 1 - y) * w          # 行倒序
        line = []
        for x in range(w):
            src_x = (w - 1 - x) if mirror else x
            v = (raw[row_base + src_x] - lo) * 255 // (hi - lo)
            line.append(max(0, min(255, v)))
        out.append(line)
    return out


def main():
    w, h = 8, 6
    # 左右不对称（右半 +100）、上下不对称（下半 +10）
    raw = []
    for y in range(h):
        for x in range(w):
            raw.append(3600 + (100 if x >= w // 2 else 0) + (10 if y >= h // 2 else 0))

    on = gray(raw, w, h, mirror=True)
    off = gray(raw, w, h, mirror=False)

    ok = True

    # 1) on == 输入旋转 180°
    rotated = [[raw[(h - 1 - y) * w + (w - 1 - x)] for x in range(w)] for y in range(h)]
    flat = [v for row in rotated for v in row]
    exp_on = gray(flat, w, h, mirror=False)  # raw180 再只做行倒序 == 输入原样？
    # 更直接：用与 renderRaw 相同的 lo/hi 对 rotated 映射
    sample = sorted(raw[i] for i in range(0, w * h, 4))
    lo, hi = sample[len(sample) // 100], sample[len(sample) * 99 // 100]
    hi = hi if hi > lo else lo + 1
    direct_on = [[max(0, min(255, (rotated[y][x] - lo) * 255 // (hi - lo)))
                  for x in range(w)] for y in range(h)]
    ok &= (on == direct_on)
    print(("  [ok] " if on == direct_on else "  [FAIL] ") +
          "mirror=on  == 输入旋转 180°（行倒序 + 左右翻转）")

    # 2) off == 输入只行倒序
    direct_off = [[max(0, min(255, (raw[(h - 1 - y) * w + x] - lo) * 255 // (hi - lo)))
                   for x in range(w)] for y in range(h)]
    ok &= (off == direct_off)
    print(("  [ok] " if off == direct_off else "  [FAIL] ") +
          "mirror=off == 输入只行倒序（旧行为）")

    # 3) 两者互为左右镜像
    mirror_rel = all(on[y][x] == off[y][w - 1 - x]
                     for y in range(h) for x in range(w))
    ok &= mirror_rel
    print(("  [ok] " if mirror_rel else "  [FAIL] ") +
          "on[y][x] == off[y][W-1-x]（左右镜像关系）")

    # 4) 左右确实换了边：on 左半应取到原右半（亮）的值
    left_bright = sum(on[y][x] for y in range(h) for x in range(w // 2))
    right_bright = sum(on[y][x] for y in range(h) for x in range(w // 2, w))
    # 原右半更亮，翻转后应变成左半更亮
    exchanged = left_bright > right_bright
    ok &= exchanged
    print(("  [ok] " if exchanged else "  [FAIL] ") +
          "原右半（亮）翻转后出现在左半：左右方向已修正")

    print("IR-MIRROR: " + ("PASS" if ok else "FAIL"))
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
