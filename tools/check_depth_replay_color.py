# -*- coding: utf-8 -*-
"""验证回放深度伪彩与采集显示逐像素一致。

原理：CaptureReplay::renderDepth 已改为直接调用采集端同一个
colorizeDepthPreview（固定 3 m 量程 LUT + 无效 0 深灰），本脚本独立用 Python
复刻该 LUT，从 depth.raw 首帧重算伪彩，与程序 REPLAY_DEPTH_DUMP 导出的 PNG
逐像素比对。全部像素相同 => 采集与回放观感严格一致。

用法：
  1) 先跑回放自测导出 PNG：
       REPLAY_DEPTH_DUMP=/tmp/depth.png RadarSystemLiteCore.exe \
           --replay-selftest <会话目录> 3
  2) python tools/check_depth_replay_color.py <会话目录> /tmp/depth.png
"""
import sys, struct
from pathlib import Path
from PIL import Image

K_MAX_M = 3.0
SCALE = 0.001  # m / LSB，RealSense D4xx 出厂默认，与采集帧 depthScale 一致


def lut():
    table = [0] * 65536
    table[0] = (20, 20, 24)  # 无效/无回波：深灰（与 C++ depthColorTable 一致）
    for v in range(1, 65536):
        t = min(255, max(0, int((v * SCALE) / K_MAX_M * 255.0)))
        f = t / 255.0
        if f < 0.25:
            r, g, b = 0.0, 4.0 * f, 1.0
        elif f < 0.5:
            r, g, b = 0.0, 1.0, 1.0 - 4.0 * (f - 0.25)
        elif f < 0.75:
            r, g, b = 4.0 * (f - 0.5), 1.0, 0.0
        else:
            r, g, b = 1.0, 1.0 - 4.0 * (f - 0.75), 0.0
        table[v] = (int(r * 255.0 + 0.5), int(g * 255.0 + 0.5),
                    int(b * 255.0 + 0.5))
    return table


def avi_wh(path):
    """从 avih 块读 dwWidth/dwHeight（与 C++ indexAvi 一致：avih 后 4 字节 size，再 +32）。"""
    d = Path(path).read_bytes()
    pos = d.find(b'avih')
    if pos < 0:
        raise RuntimeError('avi: 无 avih 块')
    w, h = struct.unpack_from('<II', d, pos + 8 + 32)
    return int(w), int(h)


def main():
    if len(sys.argv) < 3:
        print(__doc__)
        return 2
    directory = Path(sys.argv[1])
    png = Path(sys.argv[2])
    w, h = avi_wh(directory / 'video.avi')
    raw = (directory / 'depth.raw').read_bytes()
    if len(raw) < w * h * 2:
        print('FAIL: depth.raw 太小 %d < %d' % (len(raw), w * h * 2))
        return 1
    z = struct.unpack_from('<%dH' % (w * h), raw, 0)
    table = lut()
    expected = Image.new('RGB', (w, h))
    exp_px = expected.load()
    for y in range(h):
        for x in range(w):
            exp_px[x, y] = table[z[y * w + x]]

    got = Image.open(png).convert('RGB')
    if got.size != (w, h):
        print('FAIL: PNG 尺寸 %s != 期望 (%d,%d)' % (got.size, w, h))
        return 1
    gp = got.load()
    diff = 0
    first = None
    for y in range(h):
        for x in range(w):
            if gp[x, y] != exp_px[x, y]:
                diff += 1
                if first is None:
                    first = (x, y, exp_px[x, y], gp[x, y])
    total = w * h
    print('尺寸 %dx%d，逐像素比对 %d 点，差异 %d 点 (%.4f%%)'
          % (w, h, total, diff, 100.0 * diff / total))

    # 对照：模拟修复前的旧回放算法（逐帧 1%/99% 百分位自适应 + 无效 0 当距离），
    # 量化它与采集显示到底差多少——这是用户观察到"不一致"的直接证据。
    s = sorted(z)
    lo, hi = s[len(s) // 100], s[len(s) * 99 // 100]
    span = max(1, hi - lo)

    def old_color(v):
        t = min(1.0, max(0.0, (v - lo) / span))
        if t < 0.25:   return (0, int(255.0 * t / 0.25), 255)
        if t < 0.5:    return (0, 255, int(255.0 * (0.5 - t) / 0.25))
        if t < 0.75:   return (int(255.0 * (t - 0.5) / 0.25), 255, 0)
        return (255, int(255.0 * (1.0 - t) / 0.25), 0)

    old_diff = sum(1 for i in range(total) if old_color(z[i]) != table[z[i]])
    print('对照(旧自适应算法)与采集显示差异 %d 点 (%.2f%%) —— 旧回放观感确实不同'
          % (old_diff, 100.0 * old_diff / total))
    if first:
        print('首个差异  (x,y) 期望=%s 实得=%s' % (first,))
    # 额外报告无效值像素颜色，确认 0 -> 深灰
    zeros = sum(1 for v in z if v == 0)
    print('无效(0)像素 %d 个，其采集色=%s' % (zeros, table[0]))
    ok = diff == 0
    print('RESULT:', 'PASS 回放深度与采集显示逐像素一致' if ok else 'FAIL')
    return 0 if ok else 1


if __name__ == '__main__':
    sys.exit(main())
