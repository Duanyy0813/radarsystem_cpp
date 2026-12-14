#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""采集产物核查：把各路数据文件与 sync.csv 对一遍账。

用法:
    python tools/check_capture.py captures/capture_2026-11-16_16-23-47
    python tools/check_capture.py <目录> [<目录> ...]

只读，不改任何文件。按 sync.csv 表头自动识别两种结构：

【新结构（优先）】在线对齐后只写对齐帧，sync.csv 是唯一的时间记录：
    video.avi / depth.raw / huawei.dat / ti.bin / infrared.raw / skyrely.dat（按启用情况）
    sync.csv   18 列：pairIdx,refModality,tsMs,offsetMs,videoTsMs,videoErrMs,
               depthTsMs,depthErrMs,huaweiTsMs,huaweiErrMs,tiTsMs,tiErrMs,
               infraredTsMs,infraredErrMs,skyTsMs,skyErrMs,maxAbsErrMs,label
               （label = 本次采集的数据标签，每行重复；旧采集可能只有前 17 列）
    目录里只有上述数据文件 + sync.csv，不再有 metadata.json / session.json /
    ti_metadata.json 或任何 *_timestamps.csv（出现即 WARN）；RealSense 采集会多
    一个 camera_info.json（内参/外参/深度单位），有则校验内容完整。
    各数据文件帧数 = sync.csv 该列非空的行数；锚（雷达）每行都有，其余各路缺帧
    时该列留空、数据文件里少对应帧；未启用通道两列全程留空。
    检查项：无说明文件；表头/pairIdx/tsMs/offsetMs/*ErrMs/maxAbsErrMs 逐项回算；
    label 列全表一致；
    通道列成对填写或留空；t0 由 tsMs - offsetMs 反推；各路帧数=该列有效行数、字节数从文件
    本身核对；AVI 结构、ICLH/ICLT 完整帧扫描、深度非零抽样、红外原始动态照常检查。

【旧结构（兼容）】四路各一个数据文件 + 一份自己的时间戳表：

    video.avi             video_timestamps.csv
    depth.raw             depth_timestamps.csv
    huawei.dat            huawei_timestamps.csv
    ti.bin                ti_timestamps.csv        ti_metadata.json
    sync.csv              帧同步表（各模态原始帧号 + 对齐误差）
    session.json          四路 t0 与文件名清单
    metadata.json         华为侧的统计（切片/裁剪/时长）

检查项：
  1. metadata 基本字段与文件是否对得上
  2. huawei_timestamps.csv 序号连续、时间戳单调、chirp/采样数恒定、
     byteOffset 与 huawei.dat 的实际帧位置一致
  3. video_timestamps.csv 帧数 = video.avi 帧块数、时间戳单调
  4. video.avi 结构（帧数、idx1、时长）
  5. huawei.dat 逐包扫描（ICLH/ICLT、frameNum 分组、是否有重同步）
  6. 时间戳表行与 dat 里的完整帧一一对应（差一帧就是首帧被裁掉了）
  7. huawei.dat 是否只含完整帧：帧首之前无游离字节、帧尾无残余、无残帧组，
     且与 metadata 里的 huaweiFrames / huaweiFileBytes / rawTrimmedBytes 对账
  8. RealSense 深度序列：depth_timestamps.csv 的 frameIdx 连续、byteOffset 连续、
     raw 文件大小 = 帧数×宽×高×2、与 metadata.depth 对账、抽样确认深度非全零
  9. sync.csv：行数 = 基准模态帧数；各模态 *Idx 单调且在各自帧数范围内；
     *ErrMs 与 (*OffsetMs - refOffsetMs) 一致；maxAbsErrMs 取到最大值；
     并且拿 *Idx 回查各自的 *_timestamps.csv，确认索引真的指向那一帧（时间戳相等）

注：老版本（2026-11-16 之前）的目录用 frames.csv / camera.avi / raw_serial.dat /
depth_u16.raw / iwr6843/ 等旧名字，脚本会自动回退，第 2/9 项按旧表头解析。
--selftest 的回放产物时间戳是投递时刻、文件会循环拼接，相关告警属预期。
--rs-selftest 的产物没有雷达帧（华为表只有表头），帧格式与对齐检查自动跳过。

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

# 新结构（在线对齐后只写对齐帧）：sync.csv 当前 18 列，一行 = 一个对齐单元。
# 末尾 label = 本次采集的数据标签（每行重复同一个值，可为空）。
# 17 列 = 加标签之前的结构，15 列 = 加 SkyRely 之前的结构，回放/检查仍要能读。
SYNC_NEW_HEADER_18 = [
    "pairIdx", "refModality", "tsMs", "offsetMs",
    "videoTsMs", "videoErrMs", "depthTsMs", "depthErrMs",
    "huaweiTsMs", "huaweiErrMs", "tiTsMs", "tiErrMs",
    "infraredTsMs", "infraredErrMs", "skyTsMs", "skyErrMs", "maxAbsErrMs", "label",
]
SYNC_NEW_HEADER_17 = SYNC_NEW_HEADER_18[:-1]
SYNC_NEW_HEADER_15 = [c for c in SYNC_NEW_HEADER_17 if c not in ("skyTsMs", "skyErrMs")]
NEW_MODS = ("video", "depth", "huawei", "ti", "infrared", "sky")
TS_TABLES = ("video_timestamps.csv", "depth_timestamps.csv",
             "huawei_timestamps.csv", "ti_timestamps.csv", "infrared_timestamps.csv")


def sync_header(path):
    """只读 sync.csv 的表头（用于新旧结构识别）。

    采集端写的 sync.csv 带 UTF-8 BOM（让 Excel 双击能认出中文 label 列），
    所以统一用 utf-8-sig 读，BOM 会被自动去掉；不带 BOM 的旧采集同样能读。
    """
    if not path or not os.path.isfile(path):
        return []
    with open(path, encoding="utf-8-sig") as f:
        return next(csv.reader(f), [])


def is_new_structure(header):
    """新表含 videoTsMs 且不含旧表的 *Idx / refOffsetMs。"""
    return "videoTsMs" in header and "refOffsetMs" not in header


def pick(dirpath, *names):
    """按优先级找一个存在的文件（兼容新旧命名）。找不到返回 None。"""
    for name in names:
        path = os.path.join(dirpath, name)
        if os.path.isfile(path):
            return path
    return None


def scan_raw(path):
    """逐包扫描串口整帧文件（huawei.dat），按 frameNum 分组。返回统计字典。"""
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


# ---------------------------------------------------------------------------
# 表头规范化：新旧两套列名都映射成统一的键，后面的检查只认统一键
# ---------------------------------------------------------------------------
def intv(v, default=0):
    try:
        return int(v)
    except (TypeError, ValueError):
        return default


def norm_rows(path, mapping):
    """读 csv，按 mapping={统一键: (候选列名...)} 取值。"""
    if not path or not os.path.isfile(path):
        return [], []
    with open(path, encoding="utf-8") as f:
        reader = csv.DictReader(f)
        header = reader.fieldnames or []
        out = []
        for r in reader:
            item = {}
            for key, names in mapping.items():
                for name in names:
                    if name in r and r[name] not in ("", None):
                        item[key] = r[name]
                        break
            item["_raw"] = r
            out.append(item)
        return out, header


HUAWEI_COLS = {
    "idx": ("frameIdx", "index"),
    "ts": ("tsMs", "radarTsMs"),
    "off": ("offsetMs",),
    "byteOffset": ("byteOffset",),
    "bytes": ("bytes",),
    "chirps": ("chirpCount",),
    "samples": ("sampleCount",),
    "camIdx": ("camFrameIdx",),
    "camOff": ("camOffsetMs",),
}
VIDEO_COLS = {
    "idx": ("frameIdx",),
    "ts": ("tsMs",),
    "off": ("offsetMs",),
}
TI_COLS = {
    "idx": ("frameIdx",),
    "ts": ("tsMs",),
    "off": ("offsetMs", "sessionOffsetMs"),
    "byteOffset": ("byteOffset",),
    "bytes": ("bytes",),
    "gap": ("gapFilled",),
}
DEPTH_COLS = {
    "idx": ("frameIdx",),
    "ts": ("tsMs", "depthTsMs"),
    "rgbTs": ("rgbTsMs",),
    "delta": ("rgbDeltaMs", "depthOffsetMs"),
    "byteOffset": ("byteOffset",),
    "bytes": ("bytes", "z16Bytes"),
    "w": ("width",),
    "h": ("height",),
    "scale": ("depthScale",),
    "rgbIdx": ("rgbFrameIdx",),
}


def check_depth(report, dirpath, meta, avi_frames):
    """RealSense 深度序列对账（没有深度产物时静默跳过）。"""
    info = meta.get("depth")
    raw_path = pick(dirpath, "depth.raw", "depth_u16.raw")
    csv_path = pick(dirpath, "depth_timestamps.csv", "depth_frames.csv")
    declared = bool(meta.get("saved", {}).get("depthRaw"))
    if not info and not declared and not raw_path:
        return
    print("\n-- 深度序列（RealSense Z16）--")
    if not raw_path or not csv_path:
        report(WARN, "metadata 标记保存了深度，但 depth.raw / depth_timestamps.csv 缺失")
        return
    if not info:
        report(WARN, "有深度文件但 metadata 缺少 depth 段")
        return

    rows, header = norm_rows(csv_path, DEPTH_COLS)
    w = int(info.get("width", 0))
    h = int(info.get("height", 0))
    frame_bytes = w * h * 2
    raw_size = os.path.getsize(raw_path)
    deltas = [intv(r.get("delta")) for r in rows]
    max_off = max((abs(o) for o in deltas), default=0)

    idx_ok = all(intv(r.get("idx")) == i for i, r in enumerate(rows))
    off_ok = all(intv(r.get("byteOffset")) == i * frame_bytes
                 and intv(r.get("bytes"), -1) == frame_bytes for i, r in enumerate(rows))
    dim_ok = all(intv(r.get("w")) == w and intv(r.get("h")) == h for r in rows)
    scale_ok = all(abs(float(r.get("scale", 0)) - float(info.get("depthScale", 0))) < 1e-6
                   for r in rows)
    ts_ok = all(intv(b.get("ts")) > intv(a.get("ts")) for a, b in zip(rows, rows[1:]))
    size_ok = (frame_bytes > 0 and raw_size == len(rows) * frame_bytes
               and raw_size == int(info.get("bytes", -1)))
    count_ok = len(rows) == int(info.get("frames", -1))

    avi_ok = True
    if avi_frames is not None:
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
    print(f"  RGB/深度时间戳差 中位 {statistics.median(deltas) if deltas else 0:+.1f} ms "
          f"/ 最大 |{max_off}| ms | 抽样非零深度 {nonzero} 个")
    report(OK if idx_ok else WARN, "frameIdx 连续 0..N-1（= depth.raw 帧序）")
    report(OK if off_ok else WARN, "byteOffset / bytes 逐帧连续一致")
    report(OK if dim_ok and scale_ok else WARN, "宽高与深度标定逐帧一致（与 metadata 相符）")
    report(OK if size_ok and count_ok else WARN, "raw 大小、帧数与 metadata.depth 对得上")
    report(OK if avi_ok else WARN,
           "深度帧数 = 视频帧数" if avi_frames is not None else "本次无 AVI，跳过帧数对比")
    report(OK if ts_ok else WARN, "深度时间戳单调递增")
    report(OK if max_off <= 100 else WARN, "RGB 与深度时间差 ≤100 ms（同一次 frameset）")
    report(OK if nonzero > 0 else WARN, "深度值非全零")
    report(OK if abs(info.get("maxRgbDepthOffsetMs", -1) - max_off) <= 1 else WARN,
           "metadata.maxRgbDepthOffsetMs 与 csv 实测一致")


def check_ti(report, dirpath, meta_path, bin_path, csv_path):
    """TI 产物对账：帧数 / 字节数 / 偏移连续 / 时间戳 / ADC 不是空的。"""
    print("\n-- TI 雷达原始 ADC（ti.bin）--")
    meta = json.load(open(meta_path, encoding="utf-8")) if meta_path else {}
    if not meta:
        report(WARN, "缺少 ti_metadata.json")
    rows, header = norm_rows(csv_path, TI_COLS)
    print(f"  表头 {header}")

    frame_bytes = int(meta.get("frameBytes", 0))
    frames = int(meta.get("frames", -1))
    adc_bytes = int(meta.get("adcBytes", -1))
    size = os.path.getsize(bin_path)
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
           f"时间戳表行数 {len(rows)} = metadata.frames" if len(rows) == frames
           else f"时间戳表行数 {len(rows)} ≠ metadata.frames {frames}")
    report(OK if size == frames * frame_bytes == adc_bytes else WARN,
           "文件大小 = 帧数 × 每帧字节 = metadata.adcBytes"
           if size == frames * frame_bytes == adc_bytes
           else f"文件 {size} B / 帧数×每帧 {frames * frame_bytes} B / metadata {adc_bytes} B 不一致")
    report(OK if all(intv(r.get("idx")) == i for i, r in enumerate(rows)) else WARN,
           "frameIdx 连续 0..N-1（= ti.bin 帧序）")
    off_ok = all(intv(r.get("byteOffset")) == i * frame_bytes
                 and intv(r.get("bytes")) == frame_bytes for i, r in enumerate(rows))
    report(OK if off_ok else WARN, "byteOffset 逐帧连续、bytes 恒定")
    ts = [intv(r.get("ts")) for r in rows]
    report(OK if all(b > a for a, b in zip(ts, ts[1:])) else WARN, "时间戳单调递增")
    if len(ts) > 2:
        gaps = [b - a for a, b in zip(ts, ts[1:])]
        print(f"  帧间隔 中位 {statistics.median(gaps)} ms "
              f"（{1000.0 / statistics.median(gaps):.2f} fps）范围 {min(gaps)}..{max(gaps)} ms")
        report(OK if statistics.median(gaps) < 200 else WARN,
               "帧间隔没有成倍跳（<200 ms）" if statistics.median(gaps) < 200
               else f"帧间隔中位 {statistics.median(gaps)} ms，像是丢了整帧/卡顿")
    gaps_rows = [r for r in rows if intv(r.get("gap")) not in (0,)]
    report(OK if not gaps_rows else WARN,
           "没有丢包补零帧" if not gaps_rows
           else f"有 {len(gaps_rows)} 帧丢包补零（gapFilled=1，离线处理请跳过）")

    # ADC 内容抽查：首帧开头 + 中间一帧开头，看是不是全零或恒定值（写盘/组帧错位）
    bad = []
    for tag, idx in (("首帧", 0), ("中间帧", max(0, len(rows) // 2))):
        if idx >= len(rows):
            continue
        with open(bin_path, "rb") as f:
            f.seek(intv(rows[idx].get("byteOffset")))
            chunk = f.read(min(frame_bytes, 8192))
        vals = struct.unpack_from("<%dh" % (len(chunk) // 2), chunk)
        peak = max(abs(v) for v in vals)
        nz = sum(1 for v in vals if v != 0)
        print(f"  {tag}（第 {idx} 帧）前 {len(vals)} 个 int16：峰值 |{peak}|，非零 {nz}")
        if peak == 0 or nz < len(vals) // 10:
            bad.append(tag)
    report(OK if not bad else WARN,
           "ADC 有正常动态范围（不是全零/占位）" if not bad
           else f"{bad} 的 ADC 几乎全零，写盘或组帧可能错位")
    return meta


def check_session(report, dirpath, ti_rows=None):
    """四路会话对账：session.json 的 t0 是否与各路时间戳表同源。"""
    path = os.path.join(dirpath, "session.json")
    if not os.path.isfile(path):
        return
    print("\n-- session.json（四路共同时基）--")
    s = json.load(open(path, encoding="utf-8"))
    t0 = int(s.get("t0Ms", 0))
    streams = s.get("streams", {})
    enabled = [k for k, v in streams.items() if v.get("enabled")]
    print(f"  t0={t0} ({s.get('t0Iso')}) | 时长 {s.get('durationSec')} s | 启用 {enabled}")
    report(OK if t0 > 0 else WARN, "t0Ms 有效")

    # 华为那套：时间戳表的 tsMs 应 ≥ t0（录制窗口内的帧），且 offset = ts - t0
    hw_csv = pick(dirpath, "huawei_timestamps.csv", "frames.csv")
    if hw_csv:
        hw, _ = norm_rows(hw_csv, HUAWEI_COLS)
        ts = [intv(r.get("ts")) for r in hw if r.get("ts")]
        if ts:
            report(OK if min(ts) >= t0 else WARN,
                   f"华为雷达帧时间戳都在 t0 之后（最早 {min(ts) - t0:+d} ms）")
        has_off = bool(hw) and hw[0].get("off") is not None
        if has_off:
            ok = all(intv(r.get("off")) == intv(r.get("ts")) - t0 for r in hw)
            report(OK if ok else WARN, "华为 offsetMs = tsMs - t0（与另外三路同一基准）")

    # TI 那套：offsetMs 必须等于 tsMs - t0
    if ti_rows:
        ok = all(intv(r.get("off")) == intv(r.get("ts")) - t0 for r in ti_rows)
        first = intv(ti_rows[0].get("off"))
        last = intv(ti_rows[-1].get("off"))
        print(f"  TI 帧相对 t0：首帧 {first:+d} ms，末帧 {last:+d} ms")
        report(OK if ok else WARN, "TI 的 offsetMs = tsMs - t0（同一基准）")


def check_sync(report, dirpath, t0, hw_rows, video_rows, depth_rows, ti_rows):
    """sync.csv：索引是否真的指向那一帧、误差是否算对、有没有告警行。"""
    path = os.path.join(dirpath, "sync.csv")
    if not os.path.isfile(path):
        return
    print("\n-- sync.csv（帧同步表）--")
    with open(path, encoding="utf-8-sig") as f:
        all_rows = list(csv.DictReader(f))
    if not all_rows:
        report(WARN, "sync.csv 只有表头")
        return
    print(f"  {len(all_rows)} 行 | 基准 {all_rows[0].get('refModality')} | "
          f"列 {len(all_rows[0])} 个")

    ref = all_rows[0].get("refModality", "")
    # 各模态的时间戳表：用来回查 idx 是不是真的指向那一帧
    # 回查用的表：帧号 -> (时刻, 该表自己记的 offsetMs 或 None)
    def build(rows):
        out = {}
        for r in rows:
            off = r.get("off")
            out[intv(r.get("idx"))] = (intv(r.get("ts")),
                                       intv(off) if off not in (None, "") else None)
        return out

    table = {
        "huawei": build(hw_rows),
        "video": build(video_rows),
        "depth": build(depth_rows),
        "ti": build(ti_rows),
    }
    counts = {k: len(v) for k, v in table.items()}

    # 基准行的数量应当等于基准模态的帧数
    ref_count = counts.get(ref, -1)
    report(OK if ref_count >= 0 and len(all_rows) == ref_count else WARN,
           f"行数 {len(all_rows)} = 基准模态 {ref} 的帧数 {ref_count}"
           if ref_count >= 0 and len(all_rows) == ref_count
           else f"行数 {len(all_rows)} ≠ 基准模态 {ref} 的帧数（该表可能缺失）")

    idx_ok = {k: True for k in table}
    mono_ok = {k: True for k in table}
    ts_ok = {k: True for k in table}
    err_ok = True
    max_ok = True
    warn_rows = 0
    last_idx = {k: -1 for k in table}

    for row in all_rows:
        ref_off = intv(row.get("refOffsetMs"))
        row_errs = []
        for mod in table:
            raw_idx = row.get(f"{mod}Idx", "")
            if raw_idx in ("", None):
                continue
            idx = intv(raw_idx)
            off = intv(row.get(f"{mod}OffsetMs"))
            err = intv(row.get(f"{mod}ErrMs"))
            row_errs.append(abs(err))
            if counts[mod] and not (0 <= idx < counts[mod]):
                idx_ok[mod] = False
            if idx <= last_idx[mod]:
                mono_ok[mod] = False
            last_idx[mod] = idx
            # 索引回查：该帧在时间戳表里记的时刻，必须和这里的 offset 对得上。
            # 优先直接比两张表的 offsetMs（同一基准，不依赖 t0 是否拿得到）；
            # 旧表没有 offsetMs 列时才退化成 ts - t0。
            hit = table[mod].get(idx)
            if hit is not None:
                ts, own_off = hit
                if own_off is not None:
                    if own_off != off:
                        ts_ok[mod] = False
                elif t0 > 0 and ts - t0 != off:
                    ts_ok[mod] = False
            if off - ref_off != err:
                err_ok = False
        if row_errs and intv(row.get("maxAbsErrMs")) != max(row_errs):
            max_ok = False
        if not str(row.get("flag", "")).startswith("ok"):
            warn_rows += 1

    for mod in ("video", "depth", "huawei", "ti"):
        if counts[mod] == 0:
            report(OK, f"{mod}: 本次没有帧（对应列留空）")
            continue
        report(OK if idx_ok[mod] else WARN, f"{mod}: 索引都在 0..{counts[mod]-1} 范围内")
        report(OK if mono_ok[mod] else WARN, f"{mod}: 索引随对齐单元单调递增")
        report(OK if ts_ok[mod] else WARN,
               f"{mod}: 索引回查时间戳表，*OffsetMs 与那一帧的 offsetMs 一致")
    report(OK if err_ok else WARN, "每行 *ErrMs = *OffsetMs - refOffsetMs")
    report(OK if max_ok else WARN, "maxAbsErrMs = 该行各模态 |ErrMs| 的最大值")
    report(OK if warn_rows == 0 else WARN,
           "没有对齐告警行（flag 全为 ok）" if warn_rows == 0
           else f"{warn_rows} 行标了 warn：该模态那一刻掉帧/断流，按 *Idx 取帧要谨慎")


def check_new(report, dirpath):
    """新结构核查：目录里只有数据文件 + sync.csv，
    帧数/尺寸从文件本身推算。数据标签是 sync.csv 的 label 列，不再单独落文件。"""
    print("\n== 新结构：对齐后落盘（数据文件 + sync.csv，标签在 label 列）==")

    # 1. 采集目录只留数据文件 + 对齐表：任何说明文件都不该出现
    docs = [n for n in ("metadata.json", "session.json", "ti_metadata.json")
            if os.path.isfile(os.path.join(dirpath, n))]
    stale = [n for n in TS_TABLES if os.path.isfile(os.path.join(dirpath, n))]
    extra = docs + stale
    report(OK if not extra else WARN,
           "只有数据文件 + sync.csv（无 metadata/session/ti_metadata/时间戳表）"
           if not extra else f"出现说明文件：{', '.join(extra)}（应删除）")

    # 1b. 旧版本的独立标签文件：现在标签已并入 sync.csv 的 label 列，
    #     再出现 label.txt 说明是加列之前的采集，提示一下即可（不影响数据）。
    if os.path.isfile(os.path.join(dirpath, "label.txt")):
        report(WARN, "存在旧版 label.txt（现应写在 sync.csv 的 label 列，此文件可忽略）")

    # 相机标定（只有 RealSense 采集才写）：内参/深度单位/外参必须齐全。
    # 姿态估计、点云反投影都要用；没有这个文件时不做要求（UVC 采集没有）。
    cal_path = os.path.join(dirpath, "camera_info.json")
    if os.path.isfile(cal_path):
        try:
            with open(cal_path, encoding="utf-8") as f:
                cal = json.load(f)
            ci = cal["color"]["intrinsics"]
            di = cal["depth"]["intrinsics"]
            good = (float(ci.get("fx", 0)) > 0 and float(di.get("fy", 0)) > 0
                    and float(cal["depth"].get("depthScaleMPerUnit", 0)) > 0
                    and bool(cal.get("extrinsics")))
            report(OK if good else WARN,
                   "camera_info.json：彩色 fx=%.1f fy=%.1f | 深度 fx=%.1f fy=%.1f | "
                   "深度单位 %s m | 外参%s"
                   % (ci.get("fx", 0), ci.get("fy", 0), di.get("fx", 0), di.get("fy", 0),
                      cal["depth"].get("depthScaleMPerUnit"),
                      "齐" if cal.get("extrinsics") else "缺"))
        except (OSError, KeyError, ValueError, TypeError) as e:
            report(WARN, f"camera_info.json 解析失败：{e}")

    # 2. sync.csv 表头与逐项回算
    print("\n-- sync.csv（对齐单元表，新结构）--")
    with open(os.path.join(dirpath, "sync.csv"), encoding="utf-8-sig") as f:
        reader = csv.reader(f)
        header = next(reader, [])
        raw_rows = list(reader)
    header_ok = header in (SYNC_NEW_HEADER_18, SYNC_NEW_HEADER_17, SYNC_NEW_HEADER_15)
    report(OK if header_ok else WARN,
           f"表头为已知的新结构（{len(header)} 列，pairIdx..maxAbsErrMs"
           f"{' + label' if 'label' in header else ''}）" if header_ok
           else f"表头不符：期望 {SYNC_NEW_HEADER_18}，实际 {header}")
    mods = tuple(m for m in NEW_MODS if m + "TsMs" in header)
    rows = [dict(zip(header, r)) for r in raw_rows if any(x.strip() for x in r)]
    if not rows:
        report(WARN, "sync.csv 只有表头")
        return
    print(f"  {len(rows)} 行 | 基准 {rows[0].get('refModality')} | 列 {len(header)} 个")

    # 数据标签：label 列每行应重复同一个值；空标签 = 本次没选标签。
    if "label" in header:
        labels = {r.get("label", "").strip() for r in rows}
        labels.discard("")
        if not labels:
            report(OK, "label 列存在但为空（本次未选标签）")
        elif len(labels) == 1:
            report(OK, f"label 列 = {labels.pop()!r}（全表一致）")
        else:
            report(WARN, f"label 列出现多个值（同一会话应只有一个）：{sorted(labels)}")

    # t0 不再单独落盘：每行 offsetMs = tsMs - t0，任一行都能反推 t0
    t0 = intv(rows[0].get("tsMs")) - intv(rows[0].get("offsetMs"))
    t0_ok = (t0 > 0
             and all(intv(r.get("tsMs")) - intv(r.get("offsetMs")) == t0 for r in rows))
    report(OK if t0_ok else WARN,
           f"t0Ms 有效且各行一致（={t0}，由 tsMs - offsetMs 反推）")

    # 启用通道：*TsMs 列任意一行非空即视为启用
    enabled = [m for m in mods
               if any(r.get(m + "TsMs", "").strip() for r in rows)]
    print(f"  启用通道（按 sync.csv 列）：{', '.join(enabled) if enabled else '无'}")

    n = len(rows)

    report(OK if all(intv(r.get("pairIdx"), -1) == i for i, r in enumerate(rows)) else WARN,
           "pairIdx 连续 0..N-1")
    ts_list = [intv(r.get("tsMs"), -1) for r in rows]
    report(OK if all(b > a for a, b in zip(ts_list, ts_list[1:])) else WARN,
           "tsMs 严格递增")
    report(OK if all(intv(r.get("offsetMs")) == intv(r.get("tsMs")) - t0 for r in rows) else WARN,
           "offsetMs = tsMs - t0 逐行回算")

    err_ok = max_ok = blank_ok = ref_ok = True
    present = {m: 0 for m in mods}   # 各通道实际存了几帧（= 该列非空的行数）
    for r in rows:
        ts = intv(r.get("tsMs"))
        refname = r.get("refModality")
        errs = []
        for m in mods:
            tv = r.get(m + "TsMs", "").strip()
            ev = r.get(m + "ErrMs", "").strip()
            if m not in enabled:
                if tv or ev:
                    blank_ok = False
                continue
            if not tv and not ev:
                # 该组这一路缺帧（断流/没配上）：列留空，数据文件里也没有这一帧。
                # 锚那一路必须有帧（雷达完整性优先），缺了才是问题。
                if m == refname:
                    blank_ok = False
                continue
            if not tv or not ev:
                blank_ok = False      # 两列必须成对出现
                continue
            present[m] += 1
            e = intv(ev)
            if e != intv(tv) - ts:
                err_ok = False
            if m == refname and (e != 0 or intv(tv) != ts):
                ref_ok = False
            errs.append(abs(e))
        if errs and intv(r.get("maxAbsErrMs")) != max(errs):
            max_ok = False
    counts_txt = " ".join(f"{m}={present[m]}" for m in enabled)
    print(f"  各通道落盘帧数：{counts_txt}（缺帧的组该列留空）")
    report(OK if blank_ok else WARN,
           "启用列 *TsMs/*ErrMs 成对填写或同时留空，锚那一路每行都有")
    report(OK if err_ok else WARN, "*ErrMs = *TsMs - tsMs 逐行回算")
    report(OK if max_ok else WARN, "maxAbsErrMs = 各已填通道 |ErrMs| 的最大值")
    report(OK if ref_ok else WARN, "refModality 那一路 *TsMs = tsMs、*ErrMs = 0")
    refs = {r.get("refModality") for r in rows}
    report(OK if refs and refs <= set(enabled) else WARN,
           f"refModality 都是启用通道名：{sorted(refs)}")
    report(OK if len(refs) == 1 else WARN,
           f"refModality 全程不变（本次基准 {sorted(refs)}）")

    # 3. 数据文件：存在性/帧数/字节数全部从文件本身核对（无 metadata 可读）
    print("\n-- 对齐帧数据文件 --")
    avi = None
    if "video" in enabled:
        avi_path = pick(dirpath, "video.avi", "camera.avi")
        if not avi_path:
            report(WARN, "video 已启用但缺少 video.avi")
        else:
            avi = scan_avi(avi_path)
            frames, usec = avi.get("chunks", 0), avi.get("usec", 0)
            print(f"  video.avi: {avi.get('w')}x{avi.get('h')} {frames} 帧 | "
                  f"{1e6/usec:.3f} fps | 时长 {frames*usec/1e6:.3f} s")
            report(OK if frames == avi.get("total") == avi.get("idx1") else WARN,
                   "AVI 帧块数 = avih 声明 = idx1 条目")
            nv = present.get("video", 0)
            report(OK if frames == nv else WARN,
                   f"video.avi 帧数 {frames} = sync 有效 video 行 {nv}" if frames == nv
                   else f"video.avi 帧数 {frames} ≠ sync 有效 video 行 {nv}（有缺帧未留空？）")

    if "depth" in enabled:
        raw_path = pick(dirpath, "depth.raw", "depth_u16.raw")
        # RGB 与深度同一次 frameset 出帧，分辨率一致：宽高取 AVI 头
        w = intv((avi or {}).get("w"))
        h = intv((avi or {}).get("h"))
        fb = w * h * 2
        nd = present.get("depth", 0)
        if not raw_path or fb <= 0:
            report(WARN, "depth 已启用但缺少 depth.raw 或 video.avi 无法确定宽高")
        else:
            size = os.path.getsize(raw_path)
            print(f"  depth.raw: {w}x{h} {size} B（每帧 {fb} B）")
            report(OK if size == nd * fb else WARN,
                   f"depth.raw 字节数 = sync 有效 depth 行 {nd} × 宽×高×2"
                   if size == nd * fb
                   else f"depth.raw {size} B ≠ 有效 depth 行 {nd} × 每帧 {fb} B")
            with open(raw_path, "rb") as f:
                mid = (nd // 2) * fb + (h // 2) * w * 2
                f.seek(mid)
                sample = f.read(min(w * 2, 4096))
            vals = struct.unpack_from("<%dH" % (len(sample) // 2), sample)
            nonzero = sum(1 for v in vals if v != 0)
            report(OK if nonzero > 0 else WARN, "深度值非全零（抽中间帧中心行）")

    if "huawei" in enabled:
        dat = pick(dirpath, "huawei.dat", "raw_serial.dat")
        nh = present.get("huawei", 0)
        if not dat:
            report(WARN, "huawei 已启用但缺少 huawei.dat")
        else:
            raw = scan_raw(dat)
            complete = len(raw["complete"])
            partial = [g for g in raw["groups"]
               if g[1] != CHIRP_PER_FRAME]
            print(f"  huawei.dat: {raw['bytes']} B | ICLH 包 {raw['bags']} | "
                  f"完整帧 {complete} | 前导 {raw['head_bytes']} B / 尾 {raw['tail_bytes']} B")
            report(OK if raw["bad_tail"] == 0 else WARN,
                   "ICLT 包尾校验全部通过" if raw["bad_tail"] == 0
                   else f"ICLT 包尾校验失败 {raw['bad_tail']} 次")
            report(OK if not partial else WARN,
                   "无残帧（每个 frameNum 组 = 完整帧 chirp 数）" if not partial
                   else f"含 {len(partial)} 个残帧")
            report(OK if raw["head_bytes"] == 0 and raw["tail_bytes"] == 0 else WARN,
                   "帧首/帧尾无游离字节")
            report(OK if complete == nh else WARN,
                   f"huawei.dat 完整帧数 {complete} = sync 有效 huawei 行 {nh}"
                   if complete == nh
                   else f"huawei.dat 完整帧数 {complete} ≠ sync 有效 huawei 行 {nh}")
            report(OK if nh > 0 and raw["bytes"] % nh == 0 else WARN,
                   "huawei.dat 字节数能被帧数整除（定长帧）")

    if "ti" in enabled:
        binp = pick(dirpath, "ti.bin")
        nt = present.get("ti", 0)
        if not binp:
            report(WARN, "ti 已启用但缺少 ti.bin")
        else:
            size = os.path.getsize(binp)
            fb = size // nt if nt else 0
            print(f"  ti.bin: {size} B（有效 ti 行 {nt}，每帧 {fb} B）")
            report(OK if fb > 0 and size == nt * fb else WARN,
                   f"ti.bin 字节数 = sync 有效 ti 行 {nt} × 每帧字节（定长帧）")

    if "infrared" in enabled:
        ir = pick(dirpath, "infrared.raw")
        fb = 256 * 192 * 2   # 98304 B/帧，int16 小端 256×192
        ni = present.get("infrared", 0)
        if not ir:
            report(WARN, "infrared 已启用但缺少 infrared.raw")
        else:
            size = os.path.getsize(ir)
            frames = size // fb if fb else 0
            print(f"  infrared.raw: {size} B（{frames} 帧，每帧 {fb} B）")
            report(OK if fb > 0 and size == ni * fb else WARN,
                   f"infrared.raw 字节数 = sync 有效 infrared 行 {ni} × 98304（定长帧）")
            with open(ir, "rb") as f:
                first = f.read(fb)
            if len(first) == fb:
                vals = struct.unpack_from("<%dH" % (256 * 192), first)
                # 原始 A/D 偏置约 3600，有效动态 > 20 counts（非全平）
                dyn = max(vals) - min(vals)
                report(OK if dyn > 20 else WARN,
                       f"红外原始值有动态（首帧 max-min={dyn} counts，非全平）")

    if "sky" in enabled:
        sk = pick(dirpath, "skyrely.dat")
        ns = present.get("sky", 0)
        if not sk:
            report(WARN, "sky 已启用但缺少 skyrely.dat")
        else:
            data = open(sk, "rb").read()
            pos = 0
            recs = 0
            max_pts = 0
            bad = 0
            while pos + 16 <= len(data):
                if data[pos:pos + 4] != b"SKYR":
                    bad += 1
                    break
                ln, rres, vres = struct.unpack_from("<Iff", data, pos + 4)
                raw = data[pos + 16:pos + 16 + ln]
                if len(raw) != ln or ln < 6 or raw[:2] != b"\x55\xaa":
                    bad += 1
                    break
                flen = struct.unpack_from("<I", raw, 2)[0]
                ntlv, typ, cnt = struct.unpack_from("<BBH", raw, 8)
                if flen != ln - 6 or ntlv != 1 or typ != 1 or flen != 6 + cnt * 9:
                    bad += 1
                max_pts = max(max_pts, cnt)
                recs += 1
                pos += 16 + ln
            print(f"  skyrely.dat: {len(data)} B | SKYR 记录 {recs} | 单帧最多 {max_pts} 点")
            report(OK if pos == len(data) and bad == 0 else WARN,
                   "SKYR 记录头/设备帧长全部自洽（无残尾）")
            report(OK if recs == ns else WARN,
                   f"skyrely.dat 记录数 {recs} = sync 有效 sky 行 {ns}"
                   if recs == ns
                   else f"skyrely.dat 记录数 {recs} ≠ sync 有效 sky 行 {ns}")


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

    # ---- 新结构优先：sync.csv 含 *TsMs/*ErrMs 列（没有逐模态时间戳表）----
    # 旧产物走下面原有逻辑，保证兼容。
    if is_new_structure(sync_header(os.path.join(dirpath, "sync.csv"))):
        check_new(report, dirpath)
        return warn

    hw_csv = pick(dirpath, "huawei_timestamps.csv", "frames.csv")
    hw_dat = pick(dirpath, "huawei.dat", "raw_serial.dat")
    avi_path = pick(dirpath, "video.avi", "camera.avi")
    video_csv = pick(dirpath, "video_timestamps.csv")

    # ---- TI：新结构就在会话根目录；独立推流自测时是 captures/iwr6843_<时间戳>/，
    # 老结构在 iwr6843/ 子目录下（iwr6843_adc.bin + iwr6843_frames.csv）----
    ti_bin = pick(dirpath, "ti.bin", "iwr6843_adc.bin")
    ti_csv = pick(dirpath, "ti_timestamps.csv", "iwr6843_frames.csv")
    ti_meta_path = pick(dirpath, "ti_metadata.json")
    if not ti_bin:
        ti_bin = pick(os.path.join(dirpath, "iwr6843"), "iwr6843_adc.bin")
        ti_csv = ti_csv or pick(os.path.join(dirpath, "iwr6843"), "iwr6843_frames.csv")
        ti_meta_path = ti_meta_path or pick(os.path.join(dirpath, "iwr6843"), "metadata.json")
    ti_rows = []
    if ti_csv:
        ti_rows, _ = norm_rows(ti_csv, TI_COLS)

    if ti_bin or ti_csv:
        if not ti_csv:
            report(WARN, "缺少 TI 时间戳表（只有 bin：写盘中断？）")
        elif not ti_bin:
            report(WARN, "缺少 ti.bin（只落时间戳、没存原始数据？）")
        else:
            check_ti(report, dirpath, ti_meta_path, ti_bin, ti_csv)
            check_session(report, dirpath, ti_rows)
            if not hw_csv and not hw_dat:
                check_sync(report, dirpath,
                           int(json.load(open(os.path.join(dirpath, "session.json"),
                                              encoding="utf-8")).get("t0Ms", 0))
                           if os.path.isfile(os.path.join(dirpath, "session.json")) else 0,
                           [], [], [], ti_rows)
                return warn   # 只有 TI 这一路

    meta = json.load(open(meta_path, encoding="utf-8")) if os.path.isfile(meta_path) else {}
    t0 = 0
    if os.path.isfile(os.path.join(dirpath, "session.json")):
        t0 = int(json.load(open(os.path.join(dirpath, "session.json"),
                                encoding="utf-8")).get("t0Ms", 0))

    # 华为这一路没有时（只存视频/深度），仍然要核视频、深度与对齐表
    if not hw_csv:
        if avi_path or video_csv:
            print("\n-- 视频 --")
            if avi_path:
                avi = scan_avi(avi_path)
                usec = avi.get("usec", 0)
                print(f"  {avi.get('w')}x{avi.get('h')} | 帧 {avi.get('chunks')} | "
                      f"{1e6/usec:.3f} fps | 时长 {avi.get('chunks',0)*usec/1e6:.3f} s")
                report(OK if avi.get("chunks") == avi.get("total") == avi.get("idx1") else WARN,
                       "帧块数 = avih 声明 = idx1 条目")
            video_rows, _ = norm_rows(video_csv, VIDEO_COLS)
            if video_rows:
                ts = [intv(r.get("ts")) for r in video_rows]
                report(OK if all(intv(r.get("idx")) == i for i, r in enumerate(video_rows)) else WARN,
                       "video_timestamps: frameIdx 连续 0..N-1")
                report(OK if all(b > a for a, b in zip(ts, ts[1:])) else WARN,
                       "video_timestamps: 时间戳单调递增")
                report(OK if not avi_path or len(video_rows) == scan_avi(avi_path).get("chunks", 0)
                       else WARN, "video_timestamps 行数 = video.avi 帧块数")
            depth_rows, _ = norm_rows(pick(dirpath, "depth_timestamps.csv", "depth_frames.csv"),
                                      DEPTH_COLS)
            check_depth(report, dirpath, meta,
                        scan_avi(avi_path).get("chunks", 0) if avi_path else None)
            check_sync(report, dirpath, t0, [], video_rows, depth_rows, ti_rows)
            return warn
        report(WARN, "缺少 huawei_timestamps.csv")
        return warn

    hw_rows, hw_header = norm_rows(hw_csv, HUAWEI_COLS)
    video_rows, _ = norm_rows(video_csv, VIDEO_COLS)
    depth_rows, _ = norm_rows(pick(dirpath, "depth_timestamps.csv", "depth_frames.csv"),
                              DEPTH_COLS)
    # --selftest 的回放产物：没有摄像头、时间戳取投递时刻、文件会循环拼接。
    # --rs-selftest：只有 RealSense 的 RGB + 深度，没有雷达帧。
    radarless = bool(meta.get("depth")) and not hw_dat
    replay = (not radarless) and any("selftest" in str(n)
                                     for n in meta.get("notes", []))
    if replay:
        print("\n** 回放自测产物：视频/帧号/时间残差三项仅作参考 **")
    if radarless:
        print("** RealSense 自测产物：无雷达帧，跳过帧格式与对齐检查 **")

    # ---- 1. metadata ----
    print("\n-- metadata --")
    print(f"  时长 {meta.get('actualDurationSec')} s | 帧数 {meta.get('framesSaved')} | "
          f"耗时 点击→开录 {meta.get('clickToStartMs')} ms / 开录→首帧 {meta.get('startToFirstFrameMs')} ms")
    for k in ("droppedBeforeWindow", "droppedStraddleFrame",
              "droppedBundlesWithoutRawFrame"):
        if k in meta:
            print(f"  裁剪 {k} = {meta[k]}")
    hw_frames = meta.get("huaweiFrames", meta.get("rawSerialFrames"))
    hw_bytes = meta.get("huaweiFileBytes", meta.get("rawSerialFileBytes"))
    if hw_frames is not None:
        print(f"  整帧切片: huaweiFrames={hw_frames} | huaweiFileBytes={hw_bytes} | "
              f"rawTrimmedBytes={meta.get('rawTrimmedBytes')} / "
              f"{meta.get('rawTrimmedFrames')} 组 | rawBadPackets={meta.get('rawBadPackets')}")
    if meta.get("framesSaved") not in (None, len(hw_rows)):
        report(WARN, f"metadata.framesSaved={meta.get('framesSaved')} 与华为表行数 {len(hw_rows)} 不一致")
    if hw_frames is not None and hw_frames != len(hw_rows):
        report(WARN, f"metadata.huaweiFrames={hw_frames} 与华为表行数 {len(hw_rows)} 不一致")

    # ---- 2. 华为时间戳表 ----
    print("\n-- huawei_timestamps.csv --")
    print(f"  表头 {hw_header}")
    idx = [intv(r.get("idx")) for r in hw_rows]
    rt = [intv(r.get("ts")) for r in hw_rows]
    chirps = {(intv(r.get("chirps")), intv(r.get("samples"))) for r in hw_rows}
    report(OK if idx == list(range(len(hw_rows))) else WARN,
           (f"frameIdx 连续 0..{len(hw_rows)-1}" if hw_rows else "frameIdx 连续（空表）")
           if idx == list(range(len(hw_rows))) else f"frameIdx 不连续：{idx[:8]}…")
    report(OK if all(b > a for a, b in zip(rt, rt[1:])) else WARN, "雷达时间戳单调递增")
    if hw_rows:
        report(OK if chirps == {(CHIRP_PER_FRAME, 128)} else WARN, f"帧格式 {sorted(chirps)}")
    else:
        report(OK, "只有表头（本次没有华为雷达帧）")

    gaps = [b - a for a, b in zip(rt, rt[1:])]
    if gaps:
        print(f"  雷达帧间隔 中位 {statistics.median(gaps)} ms"
              f"（{len(hw_rows)/max(1e-9,(rt[-1]-rt[0])/1000):.2f} fps）"
              f" 范围 {min(gaps)}..{max(gaps)} ms")

    # ---- 3. 视频 ----
    avi_frames = None
    if avi_path:
        print("\n-- video.avi --")
        avi = scan_avi(avi_path)
        avi_frames = avi.get("chunks", 0)
        usec = avi.get("usec", 0)
        print(f"  {avi.get('w')}x{avi.get('h')} {avi.get('handler', b'?').decode(errors='replace')} "
              f"| 帧 {avi_frames} | {1e6/usec:.3f} fps | 时长 {avi_frames*usec/1e6:.3f} s")
        report(OK if avi_frames == avi.get("total") == avi.get("idx1") else WARN,
               "帧块数 = avih 声明 = idx1 条目")
        if video_rows:
            report(OK if len(video_rows) == avi_frames else WARN,
                   f"video_timestamps 行数 {len(video_rows)} = 视频帧数 {avi_frames}")
    else:
        print("\n-- video.avi -- 无")

    if video_rows:
        print("\n-- video_timestamps.csv --")
        vts = [intv(r.get("ts")) for r in video_rows]
        report(OK if all(intv(r.get("idx")) == i for i, r in enumerate(video_rows)) else WARN,
               "frameIdx 连续 0..N-1（= video.avi 帧序）")
        report(OK if all(b > a for a, b in zip(vts, vts[1:])) else WARN, "时间戳单调递增")
        if len(vts) > 2:
            vg = [b - a for a, b in zip(vts, vts[1:])]
            print(f"  视频帧间隔 中位 {statistics.median(vg)} ms"
                  f"（{1000.0/statistics.median(vg):.2f} fps）范围 {min(vg)}..{max(vg)} ms")

    # ---- 4. dat 逐包扫描 ----
    if not hw_dat:
        print("\n-- huawei.dat -- 无（本次未保存华为雷达数据）")
        check_depth(report, dirpath, meta, avi_frames)
        check_sync(report, dirpath, t0, hw_rows, video_rows, depth_rows, ti_rows)
        return warn
    print("\n-- huawei.dat --")
    raw = scan_raw(hw_dat)
    if raw["bytes"] == 0:
        print("  0 B（本次没有华为雷达字节）")
        report(OK, "空文件不进帧边界检查")
        check_depth(report, dirpath, meta, avi_frames)
        check_sync(report, dirpath, t0, hw_rows, video_rows, depth_rows, ti_rows)
        return warn
    print(f"  {raw['bytes']} B | 有效包 {raw['bags']} | payloadLen {raw['payload_lens']} | "
          f"包头前导 {raw['head_bytes']} B / 尾部残余 {raw['tail_bytes']} B")
    report(OK if raw["bad_tail"] == 0 else WARN,
           "无包尾校验失败" if raw["bad_tail"] == 0 else f"包尾校验失败 {raw['bad_tail']} 次")
    partial = [g for g in raw["groups"]
               if g[1] != CHIRP_PER_FRAME]
    print(f"  帧组 {len(raw['groups'])} 个（完整 {len(raw['complete'])}，"
          f"首尾半帧 {[(g[0], g[1]) for g in partial]}）")
    report(OK if not partial else WARN,
           "只有完整帧（无首尾残帧）" if not partial
           else f"含 {len(partial)} 个残帧（新版本应在落盘前剔除）")
    report(OK if raw["head_bytes"] == 0 and raw["tail_bytes"] == 0 else WARN,
           "文件从帧首开始、到帧尾结束（无游离字节）"
           if raw["head_bytes"] == 0 and raw["tail_bytes"] == 0
           else "首尾有游离字节（不是整帧边界）")
    seq_ok = all((b[0] - a[0]) % 16 == 1 for a, b in zip(raw["complete"], raw["complete"][1:]))
    report(OK if seq_ok else WARN,
           "frameNum 逐帧 +1（无跳帧/重同步）" if seq_ok
           else "frameNum 不连续（回放循环拼接时会跳回文件开头）",
           replay and not seq_ok)

    if hw_bytes is not None:
        file_ok = (hw_bytes == raw["bytes"]
                   and hw_frames == len(raw["complete"])
                   and meta.get("rawTrimmedBytes")
                   == meta.get("rawSerialBytes", 0) - raw["bytes"])
        report(OK if file_ok else WARN,
               "metadata 的整帧切片统计与文件对得上" if file_ok
               else "metadata 的整帧切片统计与文件不一致")

    # ---- 5. 时间戳表 ↔ dat 对账 ----
    print("\n-- huawei_timestamps.csv ↔ huawei.dat --")
    complete = raw["complete"]
    print(f"  表 {len(hw_rows)} 行 vs dat 完整帧 {len(complete)} 个", end="")
    if len(hw_rows) == len(complete):
        print("  → 一一对应")
        # 新表直接记了 byteOffset/bytes：逐行核对它是否指向真正的帧边界
        off_rows = [(r.get("byteOffset"), r.get("bytes")) for r in hw_rows]
        if all(o not in (None, "") for o, _ in off_rows):
            # 切片器给的 byteOffset 应当就是这个文件里第 i 帧的起始字节
            starts = [g[2] for g in complete]
            edges_ok = all(intv(o) == starts[i] for i, (o, _) in enumerate(off_rows))
            report(OK if edges_ok else WARN,
                   "byteOffset 逐行指向真实的帧起点" if edges_ok
                   else "byteOffset 与 dat 里的帧边界不一致（表与文件错位）")
        # 用帧起始字节偏移做线性回归，验证时间戳与字节流同源
        xs = [g[2] for g in complete]
        ys = rt
        if len(xs) > 2:
            mx, my = sum(xs) / len(xs), sum(ys) / len(ys)
            b = sum((x - mx) * (y - my) for x, y in zip(xs, ys)) / sum((x - mx) ** 2 for x in xs)
            res = [y - (my + b * (x - mx)) for x, y in zip(xs, ys)]
            worst = max(abs(r) for r in res)
            print(f"  时间戳 ↔ 字节偏移线性拟合：{1/b/1000:.2f} MB/s，"
                  f"残差 中位 {statistics.median(res):+.1f} ms / 最大 {worst:+.1f} ms")
            report(OK if worst < 20 else WARN,
                   "行与字节流对得上" if worst < 20
                   else ("回放投递抖动使残差偏大（不作错位判据）" if replay
                         else "残差偏大，表行与 dat 字节流可能错位"),
                   replay and worst >= 20)
    else:
        print()
        d = len(hw_rows) - len(complete)
        if d > 0:
            report(WARN, f"表比 dat 多 {d} 行：有行对应 dat 里凑不齐完整帧的帧"
                         f"（录制起点落在帧传输中途，见 droppedStraddleFrame）")
        else:
            report(WARN, f"表比 dat 少 {-d} 行：dat 里有帧没有对应记录")

    check_depth(report, dirpath, meta, avi_frames)
    check_sync(report, dirpath, t0, hw_rows, video_rows, depth_rows, ti_rows)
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
