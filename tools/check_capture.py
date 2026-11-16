#!/usr/bin/env python3
"""采集产物核查：把 frames.csv / camera.avi / raw_serial.dat / metadata.json 对一遍账。

用法:
    python tools/check_capture.py captures/capture_2026-11-12_22-09-26
    python tools/check_capture.py <目录> [<目录> ...]

只读，不改任何文件。检查项：
  1. metadata 基本字段与文件是否对得上
  2. frames.csv 序号连续、时间戳单调、chirp/采样数恒定
  3. 对齐偏差是否都在半个相机帧周期内（30fps ≈ ±17 ms）
  4. camera.avi 结构（帧数、idx1、时长）与 csv 的 camFrameIdx 是否自洽
  5. raw_serial.dat 逐包扫描（ICLH/ICLT、frameNum 分组、是否有重同步）
  6. csv 行与 raw 里的完整帧是否一一对应（差一帧就是首帧被裁掉了）
  7. raw_serial.dat 是否只含完整帧：帧首之前无游离字节、帧尾无残余、无残帧组，
     且与 metadata 里的 rawSerialFrames / rawSerialFileBytes / rawTrimmedBytes 对账
  8. RealSense 深度序列：depth_frames.csv 的 frameIdx 连续且等于 camera.avi 帧号、
     byteOffset 连续、raw 文件大小 = 帧数×宽×高×2、与 metadata.depth 对账、
     抽样确认深度值非全零

注：老版本（2026-11-12 之前）的采集会把录制窗口首尾的残帧也写进 raw，
第 7 项会告警，属预期。
回放文件循环拼接出来的采集产物，帧号会跳回文件开头、时间戳↔字节偏移也会
偏离直线，这两项告警同样是回放特性，不是真机数据问题。
--rs-selftest 的产物没有雷达帧（frames.csv 只有表头），第 2/3 项的帧格式与
对齐检查不适用，脚本会自动跳过而不是误报。

退出码 0=全部正常，1=有告警。
"""
import csv
import json
import os
import statistics
import struct
import sys

CHIRP_PER_FRAME = 3072
BAG_HDR = 8          # ICLH
BAG_TAIL = 4         # ICLT
CHIRP_HDR = 4
CHIRP_TAIL = 4

OK, WARN = "  ok  ", " WARN "


def scan_raw(path):
    """逐包扫描 raw_serial.dat，按 frameNum 分组。返回统计字典。"""
    data = open(path, "rb").read()
    n = len(data)
    pos = 0
    bags = bad_tail = 0
    first_iclh = -1
    groups = []          # [frameNum, chirps, startByte]
    cur = None
    payload_lens = {}
    while True:
        i = data.find(b"ICLH", pos)
        if i < 0:
            break
        if first_iclh < 0:
            first_iclh = i
        plen = int.from_bytes(data[i + 4:i + 6], "little")
        tlen = BAG_HDR + plen + BAG_TAIL
        if i + tlen > n:
            break
        if data[i + BAG_HDR + plen:i + BAG_HDR + plen + BAG_TAIL] != b"ICLT":
            bad_tail += 1
            pos = i + 1
            continue
        payload_lens[plen] = payload_lens.get(plen, 0) + 1
        bags += 1
        p = i + BAG_HDR
        parsed = 0
        off = 0
        while off + CHIRP_HDR <= plen:
            samples = ((((data[p + off + 2] & 0x0F) << 8) | data[p + off + 3]) + 1) * 2
            toff = off + CHIRP_HDR + samples * 2
            if toff + CHIRP_TAIL > plen:
                break
            fn = ((data[p + toff + 2] >> 4) & 0x0F) + 1   # 1..16
            if cur is None or fn != cur[0]:
                if cur:
                    groups.append(cur)
                cur = [fn, 0, i]
            cur[1] += 1
            parsed += 1
            off = toff + CHIRP_TAIL
        pos = i + tlen
    if cur:
        groups.append(cur)
    complete = [g for g in groups if g[1] == CHIRP_PER_FRAME]
    return {
        "bytes": n,
        "bags": bags,
        "bad_tail": bad_tail,
        "head_bytes": first_iclh,
        "tail_bytes": n - pos,
        "payload_lens": payload_lens,
        "groups": groups,
        "complete": complete,
    }


def scan_avi(path):
    data = open(path, "rb").read()
    info = {}

    def walk(start, end):
        p = start
        while p + 8 <= end:
            cid = data[p:p + 4]
            size = struct.unpack("<I", data[p + 4:p + 8])[0]
            q = p + 8
            if cid == b"LIST":
                walk(q + 4, q + size)
            elif cid == b"avih":
                usec, _mbps, _pad, flags, total, _init, streams, _sugg, w, h = \
                    struct.unpack("<10I", data[q:q + 40])
                info.update(usec=usec, total=total, w=w, h=h, streams=streams)
            elif cid == b"strh":
                scale, rate = struct.unpack("<II", data[q + 20:q + 28])
                info.update(handler=data[q + 4:q + 8], scale=scale, rate=rate,
                            length=struct.unpack("<I", data[q + 32:q + 36])[0])
            elif cid == b"idx1":
                info["idx1"] = size // 16
            elif cid in (b"00dc", b"00db"):
                info["chunks"] = info.get("chunks", 0) + 1
                info["chunk_bytes"] = info.get("chunk_bytes", 0) + size
            p = q + size + (size & 1)

    walk(12, len(data))
    return info


def check_depth(report, dirpath, meta, avi_path):
    """RealSense 深度序列对账（没有深度产物时静默跳过）。"""
    info = meta.get("depth")
    raw_path = os.path.join(dirpath, "depth_u16.raw")
    csv_path = os.path.join(dirpath, "depth_frames.csv")
    declared = bool(meta.get("saved", {}).get("depthRaw"))
    if not info and not declared and not os.path.isfile(raw_path):
        return
    print("\n-- 深度序列（RealSense Z16）--")
    if not os.path.isfile(raw_path) or not os.path.isfile(csv_path):
        report(WARN, "metadata 标记保存了深度，但 depth_u16.raw / depth_frames.csv 缺失")
        return
    if not info:
        report(WARN, "有深度文件但 metadata 缺少 depth 段")
        return

    rows = list(csv.DictReader(open(csv_path, encoding="utf-8")))
    w = int(info.get("width", 0))
    h = int(info.get("height", 0))
    frame_bytes = w * h * 2
    raw_size = os.path.getsize(raw_path)
    offsets = [int(r["depthOffsetMs"]) for r in rows]
    max_off = max((abs(o) for o in offsets), default=0)

    def iv(row, key):
        return int(row[key])

    idx_ok = all(iv(r, "frameIdx") == i for i, r in enumerate(rows))
    off_ok = all(iv(r, "byteOffset") == i * frame_bytes
                 and iv(r, "z16Bytes") == frame_bytes for i, r in enumerate(rows))
    dim_ok = all(iv(r, "width") == w and iv(r, "height") == h for r in rows)
    scale_ok = all(abs(float(r["depthScale"]) - float(info.get("depthScale", 0))) < 1e-6
                   for r in rows)
    ts_ok = all(iv(b, "rgbTsMs") > iv(a, "rgbTsMs")
                and iv(b, "depthTsMs") >= iv(a, "depthTsMs")
                for a, b in zip(rows, rows[1:]))
    size_ok = (frame_bytes > 0 and raw_size == len(rows) * frame_bytes
               and raw_size == int(info.get("bytes", -1)))
    count_ok = len(rows) == int(info.get("frames", -1))

    avi_frames = None
    avi_ok = True
    if os.path.isfile(avi_path):
        avi_frames = scan_avi(avi_path).get("chunks", 0)
        avi_ok = avi_frames == len(rows)

    # 抽中间一帧的中心一行，确认写进去的是真实深度而不是全零占位
    nonzero = 0
    if rows and frame_bytes > 0:
        with open(raw_path, "rb") as f:
            mid = (len(rows) // 2) * frame_bytes + (h // 2) * w * 2
            f.seek(mid)
            sample = f.read(min(w * 2, 4096))
        vals = struct.unpack_from("<%dH" % (len(sample) // 2), sample)
        nonzero = sum(1 for v in vals if v != 0)

    print(f"  {w}x{h} | {len(rows)} 帧 | raw {raw_size} B（每帧 {frame_bytes} B）| "
          f"scale={info.get('depthScale')} | AVI {avi_frames} 帧")
    print(f"  RGB/深度时间戳差 中位 {statistics.median(offsets) if offsets else 0:+.1f} ms "
          f"/ 最大 |{max_off}| ms | 抽样非零深度 {nonzero} 个")
    report(OK if idx_ok else WARN, "frameIdx 连续 0..N-1（= camera.avi 帧号）")
    report(OK if off_ok else WARN, "byteOffset / z16Bytes 逐帧连续一致")
    report(OK if dim_ok and scale_ok else WARN, "宽高与深度标定逐帧一致（与 metadata 相符）")
    report(OK if size_ok and count_ok else WARN,
           "raw 大小、帧数与 metadata.depth 对得上")
    report(OK if avi_ok else WARN,
           "深度帧数 = camera.avi 帧数" if avi_frames is not None else "本次无 AVI，跳过帧号对比")
    report(OK if ts_ok else WARN, "RGB/深度时间戳单调递增")
    report(OK if max_off <= 100 else WARN,
           "RGB 与深度时间差 ≤100 ms（同一次 frameset）")
    report(OK if nonzero > 0 else WARN, "深度值非全零")
    report(OK if abs(info.get("maxRgbDepthOffsetMs", -1) - max_off) <= 1 else WARN,
           "metadata.maxRgbDepthOffsetMs 与 csv 实测一致")


def check_iwr(report, dirpath, meta, rows, adc_path, csv_path):
    """IWR6843 产物对账：帧数 / 字节数 / 偏移连续 / 时间戳 / ADC 不是空的。"""
    print("\n-- IWR6843 原始 ADC --")
    frame_bytes = int(meta.get("frameBytes", 0))
    frames = int(meta.get("frames", -1))
    adc_bytes = int(meta.get("adcBytes", -1))
    size = os.path.getsize(adc_path)
    n = int(meta.get("numAdcSamples", 0))
    loops = int(meta.get("numLoops", 0))
    rx = int(meta.get("numRx", 0))
    tx = int(meta.get("numTx", 0))
    expect_bytes = n * loops * rx * tx * 4
    print(f"  {frames} 帧 | 每帧 {frame_bytes} B | 文件 {size} B | "
          f"{n} 采样 x {loops} 脉冲 x {rx}RX x {tx}TX")
    print(f"  ΔR {meta.get('rangeResolutionM')} m | 不模糊 {meta.get('maxRangeM')} m | "
          f"Δv {meta.get('velocityResolutionMps')} m/s | "
          f"实测 {meta.get('measuredFps')} fps | 时长 {meta.get('durationSec')} s")
    report(OK if frame_bytes == expect_bytes else WARN,
           "每帧字节数 = 采样×脉冲×RX×TX×4" if frame_bytes == expect_bytes
           else f"每帧字节数 {frame_bytes} ≠ 推算 {expect_bytes}（参数与配置不一致？）")
    report(OK if len(rows) == frames else WARN,
           f"csv 行数 {len(rows)} = metadata.frames" if len(rows) == frames
           else f"csv 行数 {len(rows)} ≠ metadata.frames {frames}")
    report(OK if size == frames * frame_bytes == adc_bytes else WARN,
           "文件大小 = 帧数 × 每帧字节 = metadata.adcBytes" if size == frames * frame_bytes == adc_bytes
           else f"文件 {size} B / 帧数×每帧 {frames * frame_bytes} B / metadata {adc_bytes} B 三者不一致")
    off_ok = all(int(r["byteOffset"]) == i * frame_bytes and int(r["bytes"]) == frame_bytes
                 for i, r in enumerate(rows))
    report(OK if off_ok else WARN, "byteOffset 逐帧连续、bytes 恒定")
    ts = [int(r["tsMs"]) for r in rows]
    report(OK if all(b > a for a, b in zip(ts, ts[1:])) else WARN, "时间戳单调递增")
    if len(ts) > 2:
        gaps = [b - a for a, b in zip(ts, ts[1:])]
        print(f"  帧间隔 中位 {statistics.median(gaps)} ms "
              f"（{1000.0 / statistics.median(gaps):.2f} fps）范围 {min(gaps)}..{max(gaps)} ms")
        report(OK if statistics.median(gaps) < 200 else WARN,
               "帧间隔没有成倍跳（<200 ms）" if statistics.median(gaps) < 200
               else f"帧间隔中位 {statistics.median(gaps)} ms，像是丢了整帧/卡顿")

    # ADC 内容抽查：首帧开头 + 中间一帧开头，看是不是全零或恒定值（写盘/组帧错位）
    bad = []
    for tag, idx in (("首帧", 0), ("中间帧", max(0, len(rows) // 2))):
        if idx >= len(rows):
            continue
        with open(adc_path, "rb") as f:
            f.seek(int(rows[idx]["byteOffset"]))
            chunk = f.read(min(frame_bytes, 8192))
        vals = struct.unpack_from("<%dh" % (len(chunk) // 2), chunk)
        peak = max(abs(v) for v in vals)
        nonzero = sum(1 for v in vals if v != 0)
        print(f"  {tag}（第 {idx} 帧）前 {len(vals)} 个 int16：峰值 |{peak}|，非零 {nonzero}")
        if peak == 0 or nonzero < len(vals) // 10:
            bad.append(tag)
    report(OK if not bad else WARN,
           "ADC 有正常动态范围（不是全零/占位）" if not bad
           else f"{bad} 的 ADC 几乎全零，写盘或组帧可能错位")


def check_session(report, dirpath, iwr_dir):
    """四路会话对账：session.json 的 t0 是否与各路 csv 的时间戳同源。"""
    path = os.path.join(dirpath, "session.json")
    if not os.path.isfile(path):
        return
    print("\n-- session.json（四路共同时基）--")
    s = json.load(open(path, encoding="utf-8"))
    t0 = int(s.get("t0Ms", 0))
    streams = s.get("streams", {})
    enabled = [k for k, v in streams.items() if v.get("enabled")]
    print(f"  t0={t0} ({s.get('t0Iso')}) | 时长 {s.get('durationSec')} s | "
          f"启用 {enabled}")
    report(OK if t0 > 0 else WARN, "t0Ms 有效")

    # 华为那套：frames.csv 的 radarTsMs 应 ≥ t0（录制窗口内的帧）
    csv_path = os.path.join(dirpath, "frames.csv")
    if os.path.isfile(csv_path):
        rows = list(csv.DictReader(open(csv_path, encoding="utf-8")))
        rt = [int(r["radarTsMs"]) for r in rows if r.get("radarTsMs")]
        if rt:
            report(OK if min(rt) >= t0 else WARN,
                   f"华为雷达帧时间戳都在 t0 之后（最早 {min(rt) - t0:+d} ms）")

    # TI 那套：sessionOffsetMs 必须等于 tsMs - t0
    iwr_csv = os.path.join(iwr_dir, "iwr6843_frames.csv")
    if os.path.isfile(iwr_csv):
        rows = list(csv.DictReader(open(iwr_csv, encoding="utf-8")))
        ok = bool(rows) and all(int(r["sessionOffsetMs"]) == int(r["tsMs"]) - t0
                                for r in rows if "sessionOffsetMs" in r)
        if rows:
            first = int(rows[0]["sessionOffsetMs"])
            last = int(rows[-1]["sessionOffsetMs"])
            print(f"  TI 帧相对 t0：首帧 {first:+d} ms，末帧 {last:+d} ms")
            report(OK if ok else WARN, "TI 的 sessionOffsetMs = tsMs - t0（同一基准）")
        gaps = [r for r in rows if r.get("gapFilled", "0") not in ("0", "")]
        report(OK if not gaps else WARN,
               "TI 没有补零坏帧" if not gaps
               else f"TI 有 {len(gaps)} 帧丢包补零（gapFilled=1，离线处理请跳过）")


def check(dirpath):
    print("=" * 78)
    print(dirpath)
    print("=" * 78)
    warn = 0

    def report(flag, text, soft=False):
        """soft=True 只打印不计数（回放自测的已知特性）。"""
        nonlocal warn
        if soft:
            print(f"[info] {text}")
            return
        print(f"[{flag}] {text}")
        if flag == WARN:
            warn += 1

    meta_path = os.path.join(dirpath, "metadata.json")
    csv_path = os.path.join(dirpath, "frames.csv")
    raw_path = os.path.join(dirpath, "raw_serial.dat")
    avi_path = os.path.join(dirpath, "camera.avi")

    # ---- IWR6843 目录：另一条链路，产物名与华为那套完全不同，单独走一套检查 ----
    # 四路同步采集时它在 <会话目录>/iwr6843/ 下，与视频/深度/华为雷达同处一个会话；
    # 单独推流 + 自测时仍是 captures/iwr6843_<时间戳>/ 这个独立目录。
    iwr_dir = os.path.join(dirpath, "iwr6843")
    if not os.path.isdir(iwr_dir):
        iwr_dir = dirpath
    iwr_csv = os.path.join(iwr_dir, "iwr6843_frames.csv")
    iwr_adc = os.path.join(iwr_dir, "iwr6843_adc.bin")
    if os.path.isfile(iwr_csv) or os.path.isfile(iwr_adc):
        if not os.path.isfile(iwr_csv):
            report(WARN, "缺少 iwr6843_frames.csv（只有 adc.bin：写盘中断？）")
        elif not os.path.isfile(iwr_adc):
            report(WARN, "缺少 iwr6843_adc.bin（只落帧索引、没存原始数据？）")
        else:
            iwr_meta_path = os.path.join(iwr_dir, "metadata.json")
            iwr_meta = (json.load(open(iwr_meta_path, encoding="utf-8"))
                        if os.path.isfile(iwr_meta_path) else {})
            if not iwr_meta:
                report(WARN, "缺少 IWR6843 的 metadata.json")
            rows = list(csv.DictReader(open(iwr_csv, encoding="utf-8")))
            check_iwr(report, iwr_dir, iwr_meta, rows, iwr_adc, iwr_csv)
            check_session(report, dirpath, iwr_dir)
            if iwr_dir == dirpath:
                return warn   # 独立目录：只有 TI 这一路，没有华为那套可核

    if not os.path.isfile(csv_path):
        report(WARN, "缺少 frames.csv")
        return warn

    meta = json.load(open(meta_path, encoding="utf-8")) if os.path.isfile(meta_path) else {}
    rows = list(csv.DictReader(open(csv_path, encoding="utf-8")))
    # --selftest 的回放产物：没有摄像头、时间戳取投递时刻、文件会循环拼接。
    # 这三类告警是回放特性，不当成数据问题，但仍把数值打出来。
    # --rs-selftest：只有 RealSense 的 RGB + 深度，没有雷达帧，frames.csv 只有表头。
    # 帧格式 / 对齐 / 视频映射这几项不适用，跳过而不是当异常报出来。
    # 它是真机数据（不是回放），所以不能再套 replay 那套「时间戳是投递时刻」的豁免。
    radarless = bool(meta.get("depth")) and not os.path.isfile(raw_path)
    replay = (not radarless) and any("selftest" in str(n)
                                     for n in meta.get("notes", []))
    if replay:
        print("\n** 回放自测产物：视频/帧号/时间残差三项仅作参考 **")
    if radarless:
        print("** RealSense 自测产物：无雷达帧，跳过 frames.csv 帧格式与对齐检查 **")

    def gv(row, key):
        v = row.get(key, "")
        return int(v) if v not in ("", None) else None

    # ---- 1. metadata ----
    print("\n-- metadata --")
    print(f"  时长 {meta.get('actualDurationSec')} s | 帧数 {meta.get('framesSaved')} | "
          f"耗时 点击→开录 {meta.get('clickToStartMs')} ms / 开录→首帧 {meta.get('startToFirstFrameMs')} ms")
    for k in ("droppedBeforeWindow", "droppedStraddleFrame",
              "droppedBundlesWithoutRawFrame"):
        if k in meta:
            print(f"  裁剪 {k} = {meta[k]}")
    if "rawSerialFrames" in meta:
        print(f"  整帧切片: rawSerialFrames={meta['rawSerialFrames']} | "
              f"rawSerialFileBytes={meta.get('rawSerialFileBytes')} | "
              f"rawTrimmedBytes={meta.get('rawTrimmedBytes')} / "
              f"{meta.get('rawTrimmedFrames')} 组 | rawBadPackets={meta.get('rawBadPackets')}")
    if meta.get("framesSaved") not in (None, len(rows)):
        report(WARN, f"metadata.framesSaved={meta.get('framesSaved')} 与 csv 行数 {len(rows)} 不一致")
    if "rawSerialFrames" in meta and meta["rawSerialFrames"] != len(rows):
        report(WARN, f"metadata.rawSerialFrames={meta['rawSerialFrames']} 与 csv 行数 {len(rows)} 不一致")

    # ---- 2. csv 内部 ----
    print("\n-- frames.csv --")
    idx = [gv(r, "index") for r in rows]
    rt = [gv(r, "radarTsMs") for r in rows]
    ci = [gv(r, "camFrameIdx") for r in rows]
    off = [gv(r, "camOffsetMs") for r in rows]
    chirps = {(gv(r, "chirpCount"), gv(r, "sampleCount")) for r in rows}
    report(OK if idx == list(range(len(rows))) else WARN,
           (f"index 连续 0..{len(rows)-1}" if rows else "index 连续（空表）")
           if idx == list(range(len(rows))) else f"index 不连续：{idx[:8]}…")
    report(OK if all(b > a for a, b in zip(rt, rt[1:])) else WARN, "雷达时间戳单调递增")
    if rows:
        report(OK if chirps == {(CHIRP_PER_FRAME, 128)} else WARN, f"帧格式 {sorted(chirps)}")
    else:
        report(OK, "frames.csv 只有表头（本次没有雷达帧）")

    gaps = [b - a for a, b in zip(rt, rt[1:])]
    if gaps:
        print(f"  雷达帧间隔 中位 {statistics.median(gaps)} ms（{len(rows)/max(1e-9,(rt[-1]-rt[0])/1000):.2f} fps）"
              f" 范围 {min(gaps)}..{max(gaps)} ms")

    # ---- 3. 对齐偏差 ----
    print("\n-- 视频对齐 --")
    valid = [o for o in off if o is not None]
    if not valid:
        report(WARN,
               "没有任何行配到视频帧（回放自测未开摄像头）" if not radarless
               else "无雷达帧，不做视频对齐（RealSense 自测）",
               replay or radarless)
    else:
        over = [o for o in valid if abs(o) > 17]
        print(f"  有视频 {len(valid)}/{len(rows)} 行 | 偏差 平均 {sum(valid)/len(valid):+.1f} ms "
              f"范围 {min(valid):+d}..{max(valid):+d} ms")
        report(OK if not over else WARN,
               f"全部落在 ±17 ms（半帧）以内" if not over
               else f"{len(over)} 行超出 ±17 ms：{over[:8]}")

    # ---- 4. camera.avi ----
    if os.path.isfile(avi_path):
        print("\n-- camera.avi --")
        avi = scan_avi(avi_path)
        usec = avi.get("usec", 0)
        print(f"  {avi.get('w')}x{avi.get('h')} {avi.get('handler', b'?').decode(errors='replace')} "
              f"| 帧 {avi.get('chunks')} | {1e6/usec:.3f} fps | 时长 {avi.get('chunks',0)*usec/1e6:.3f} s")
        report(OK if avi.get("chunks") == avi.get("total") == avi.get("idx1") else WARN,
               "帧块数 = avih 声明 = idx1 条目")
        mapped = [c for c in ci if c is not None]
        if mapped:
            report(OK if all(c < avi.get("chunks", 0) for c in mapped) else WARN,
                   f"camFrameIdx {min(mapped)}..{max(mapped)} 均在视频范围内")
            report(OK if all(b > a for a, b in zip(mapped, mapped[1:])) else WARN,
                   f"camFrameIdx 严格递增（未被映射的视频帧 {avi.get('chunks',0)-len(set(mapped))} 个）")
    else:
        print("\n-- camera.avi -- 无")

    # ---- 5. raw_serial.dat ----
    if not os.path.isfile(raw_path):
        print("\n-- raw_serial.dat -- 无（本次未保存雷达数据）")
        check_depth(report, dirpath, meta, avi_path)
        return warn
    print("\n-- raw_serial.dat --")
    raw = scan_raw(raw_path)
    if raw["bytes"] == 0:
        # 四路会话里没有接华为雷达时就会这样（TI 那路照常存），不算异常
        print("  0 B（本次没有华为雷达字节）")
        report(OK, "空文件不进帧边界检查")
        check_depth(report, dirpath, meta, avi_path)
        return warn
    print(f"  {raw['bytes']} B | 有效包 {raw['bags']} | payloadLen {raw['payload_lens']} | "
          f"包头前导 {raw['head_bytes']} B / 尾部残余 {raw['tail_bytes']} B")
    report(OK if raw["bad_tail"] == 0 else WARN,
           "无包尾校验失败" if raw["bad_tail"] == 0 else f"包尾校验失败 {raw['bad_tail']} 次")
    partial = [g for g in raw["groups"] if g[1] != CHIRP_PER_FRAME]
    print(f"  帧组 {len(raw['groups'])} 个（完整 {len(raw['complete'])}，"
          f"首尾半帧 {[(g[0], g[1]) for g in partial]}）")
    report(OK if not partial else WARN,
           "只有完整帧（无首尾残帧）" if not partial
           else f"含 {len(partial)} 个残帧（新版本应在落盘前剔除）")
    report(OK if raw["head_bytes"] == 0 and raw["tail_bytes"] == 0 else WARN,
           "文件从帧首开始、到帧尾结束（无游离字节）"
           if raw["head_bytes"] == 0 and raw["tail_bytes"] == 0
           else "首尾有游离字节（不是整帧边界）")
    # frameNum 应逐帧 +1（4bit 回绕）
    seq_ok = all((b[0] - a[0]) % 16 == 1 for a, b in zip(raw["complete"], raw["complete"][1:]))
    report(OK if seq_ok else WARN,
           "frameNum 逐帧 +1（无跳帧/重同步）" if seq_ok
           else "frameNum 不连续（回放循环拼接时会跳回文件开头）",
           replay and not seq_ok)
    if not seq_ok:
        jumps = [(i + 1, a[0], b[0]) for i, (a, b) in
                 enumerate(zip(raw["complete"], raw["complete"][1:])) if (b[0] - a[0]) % 16 != 1]
        print(f"  帧号跳变位置（行号, 前, 后）{jumps[:5]}；回放文件循环拼接时会跳回开头，属预期")

    # 与 metadata 的整帧切片统计对账
    if "rawSerialFileBytes" in meta:
        file_ok = (meta.get("rawSerialFileBytes") == raw["bytes"]
                   and meta.get("rawSerialFrames") == len(raw["complete"])
                   and meta.get("rawTrimmedBytes")
                   == meta.get("rawSerialBytes", 0) - raw["bytes"])
        report(OK if file_ok else WARN,
               "metadata 的整帧切片统计与文件对得上" if file_ok
               else "metadata 的整帧切片统计与文件不一致")

    # ---- 6. csv 与 raw 对账 ----
    print("\n-- csv ↔ raw 对账 --")
    complete = raw["complete"]
    print(f"  csv {len(rows)} 行 vs raw 完整帧 {len(complete)} 个", end="")
    if len(rows) == len(complete):
        print("  → 一一对应")
        # 用帧结束字节偏移做线性回归，验证时间戳与字节流同源
        xs = [g[2] for g in complete]
        ys = rt
        if len(xs) > 2:
            mx, my = sum(xs) / len(xs), sum(ys) / len(ys)
            b = sum((x - mx) * (y - my) for x, y in zip(xs, ys)) / sum((x - mx) ** 2 for x in xs)
            res = [y - (my + b * (x - mx)) for x, y in zip(xs, ys)]
            worst = max(abs(r) for r in res)
            print(f"  时间戳 ↔ 字节偏移线性拟合：{1/b/1000:.2f} MB/s，"
                  f"残差 中位 {statistics.median(res):+.1f} ms / 最大 {worst:+.1f} ms")
            # 真机（帧时间戳取串口批次到达时刻）通常 < 2 ms；回放的时刻是投递时刻，
            # 解析线程排队会让它抖到十几毫秒，所以阈值放到 20 ms 只抓真正的错位。
            report(OK if worst < 20 else WARN,
                   "行与字节流对得上" if worst < 20
                   else ("回放投递抖动使残差偏大（不作错位判据）" if replay
                         else "残差偏大，csv 行与 raw 字节流可能错位"),
                   replay and worst >= 20)
            if worst >= 20:
                print("  （回放循环拼接 / 投递时刻抖动会让时间戳↔字节偏移偏离直线，"
                      "真机采集正常应 < 2 ms）")
    else:
        print()
        d = len(rows) - len(complete)
        if d > 0:
            report(WARN, f"csv 比 raw 多 {d} 行：有行对应 raw 里凑不齐完整帧的帧"
                         f"（录制起点落在帧传输中途，见 droppedStraddleFrame）")
        else:
            report(WARN, f"csv 比 raw 少 {-d} 行：raw 里有帧没有对应记录")

    check_depth(report, dirpath, meta, avi_path)
    return warn


def main(argv):
    targets = argv[1:]
    if not targets:
        print(__doc__)
        return 2
    total = 0
    for t in targets:
        if os.path.isdir(t):
            total += check(t)
            print()
        else:
            print(f"跳过（不是目录）: {t}")
    print(f"结果：{'全部正常' if total == 0 else f'{total} 项告警'}")
    return 0 if total == 0 else 1


if __name__ == "__main__":
    sys.exit(main(sys.argv))
