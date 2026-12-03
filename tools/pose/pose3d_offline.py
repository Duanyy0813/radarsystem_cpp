#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""采集目录 → 人体 2D/3D 关节点（离线，单/多人中的单人）。

输入（一次采集目录）：
  video.avi          逐帧 MJPEG（原始彩色分辨率）
  depth.raw          uint16 小端 Z16，逐帧连续
  sync.csv           逐路真实采集时刻（videoTsMs / depthTsMs，Unix ms）
  camera_info.json   RealSense 标定：彩色/深度内参、深度单位、两路外参
                     （没有的旧采集可用 --camera-info 指定一份；整个文件缺
                     失时按内置 D435i 640x480 默认标定继续，并打印告警）
                     缺少外参时依次回退：colorToDepth 反算 → 单位外参
                     （旋转=I，平移=0，不补偿约 15 mm 深彩基线）并打印告警

处理链：
  1. MediaPipe Pose 在彩色帧上出 33 个 2D 关键点（归一化坐标 + 可见度）；
  2. 深度点云按「深度内参 + 深度单位」反投影，用 depth→color 外参变到彩色
     相机系，再按彩色内参投影，得到与彩色像素对齐的 Z 图（等价 rs2 align，
     忽略彩色畸变——和 SDK align 的近似一致）；
  3. 每个关键点在对齐 Z 图 5x5 邻域取有效值中位数，结合彩色内参反算
     相机坐标系下的米制 3D 点 (X, Y, Z)，同时给出以骨盆为原点的相对坐标。

输出（默认 <采集目录>/pose3d/）：
  pose3d.csv        逐帧逐关节长表：像素坐标、可见度、深度、米制 XYZ、相对 XYZ
  pose3d.json       逐帧结构：是否检出、覆盖率、关节列表
  run_info.json     本次参数 + 使用的标定快照（可复现）
  pose_overlay.avi  2D 骨架叠加视频（--no-overlay 关闭）

默认只输出 15 个雷达级大关节（head/neck/肩/肘/腕/骨盆/髋/膝/踝），
去掉眼、耳、嘴、手指、脚跟/脚尖；需要 MediaPipe 原始 33 关节时加
--joint-set full。所有 3D 关节默认做「中值 + One-Euro」时序平滑，
--smooth none 可关闭。

用法（Python 3.10~3.12；3.13 还没有 mediapipe 轮子）：
  pip install -r tools/pose/requirements-pose3d.txt
  python tools/pose/pose3d_offline.py <采集目录>
  python tools/pose/pose3d_offline.py <采集目录> --model-complexity 2 --no-overlay
  python tools/pose/pose3d_view.py <采集目录>          # 3D 查看骨骼（同目录）

注意：
  - mediapipe 1.x 移除了 solutions API，这里用的是 0.10.21；
  - 首次创建 Pose 时会联网下载 pose_landmark_lite.tflite（几 MB），之后离线可用。

说明：
  - 只处理有 videoTsMs 的帧；深度按时间戳就近匹配（默认 ±40 ms），
    匹配不上时该帧只有 2D/单目 z，米制 3D 留空并在 CSV 里标 has_depth=0。
  - 单人模型：画面里多人时只会跟住最先检出的那一个。
  - 米制精度取决于深度对齐：运行结束会打印对齐覆盖率，明显偏低（<35%）
    说明 camera_info.json 的档位/内参和这批数据不匹配。
"""
import argparse
import bisect
import csv
import json
import math
import os
import struct
import sys
import time

try:
    import numpy as np
except ImportError:  # pragma: no cover
    sys.exit("需要 numpy：pip install numpy")

JOINTS = [
    "nose", "left_eye_inner", "left_eye", "left_eye_outer",
    "right_eye_inner", "right_eye", "right_eye_outer",
    "left_ear", "right_ear", "mouth_left", "mouth_right",
    "left_shoulder", "right_shoulder", "left_elbow", "right_elbow",
    "left_wrist", "right_wrist", "left_pinky", "right_pinky",
    "left_index", "right_index", "left_thumb", "right_thumb",
    "left_hip", "right_hip", "left_knee", "right_knee",
    "left_ankle", "right_ankle", "left_heel", "right_heel",
    "left_foot_index", "right_foot_index",
]

# 雷达级骨骼：只保留大关节，去掉眼、耳、嘴、手指、脚跟/脚尖。
# head 取 MediaPipe nose；neck/pelvis 由肩/髋中点派生。
BODY_JOINTS = [
    "head", "neck",
    "left_shoulder", "right_shoulder",
    "left_elbow", "right_elbow",
    "left_wrist", "right_wrist",
    "pelvis",
    "left_hip", "right_hip",
    "left_knee", "right_knee",
    "left_ankle", "right_ankle",
]
BODY_SOURCE = {
    "head": "nose",
    "left_shoulder": "left_shoulder",
    "right_shoulder": "right_shoulder",
    "left_elbow": "left_elbow",
    "right_elbow": "right_elbow",
    "left_wrist": "left_wrist",
    "right_wrist": "right_wrist",
    "left_hip": "left_hip",
    "right_hip": "right_hip",
    "left_knee": "left_knee",
    "right_knee": "right_knee",
    "left_ankle": "left_ankle",
    "right_ankle": "right_ankle",
}
BODY_DERIVED = {
    "neck": ("left_shoulder", "right_shoulder"),
    "pelvis": ("left_hip", "right_hip"),
}
BODY_CONNECTIONS = [
    ("head", "neck"),
    ("neck", "left_shoulder"), ("neck", "right_shoulder"),
    ("left_shoulder", "right_shoulder"),
    ("neck", "pelvis"),
    ("left_shoulder", "left_elbow"), ("left_elbow", "left_wrist"),
    ("right_shoulder", "right_elbow"), ("right_elbow", "right_wrist"),
    ("pelvis", "left_hip"), ("pelvis", "right_hip"),
    ("left_hip", "right_hip"),
    ("left_hip", "left_knee"), ("left_knee", "left_ankle"),
    ("right_hip", "right_knee"), ("right_knee", "right_ankle"),
]


# ---------------------------------------------------------------------------
# 采集目录读取
# ---------------------------------------------------------------------------

def parse_avi(path):
    """读取 MjpegAviWriter 的产物：224 字节定长头 + movi/00dc 块。"""
    with open(path, "rb") as f:
        data = f.read()
    if data[:4] != b"RIFF" or data[8:12] != b"AVI ":
        raise ValueError("video.avi 不是 RIFF/AVI")
    width = struct.unpack_from("<I", data, 64)[0]
    height = struct.unpack_from("<I", data, 68)[0]
    movi = data.find(b"movi", 0, 4096)
    if movi < 0:
        raise ValueError("video.avi 找不到 movi")
    frames = []
    p = movi + 4
    while p + 8 <= len(data):
        fourcc = data[p:p + 4]
        if fourcc == b"00dc":
            size = struct.unpack_from("<I", data, p + 4)[0]
            jpeg = data[p + 8:p + 8 + size]
            if len(jpeg) != size or not jpeg.startswith(b"\xff\xd8"):
                raise ValueError("video.avi 第 %d 帧损坏" % len(frames))
            frames.append(jpeg)
            p += 8 + size + (size & 1)
        elif fourcc == b"idx1":
            break
        else:
            raise ValueError("video.avi 出现未知块 %r" % fourcc)
    if not frames:
        raise ValueError("video.avi 没有帧")
    return width, height, frames


def read_sync(path):
    with open(path, "r", encoding="utf-8-sig", newline="") as f:
        rows = list(csv.DictReader(f))
    if not rows:
        raise ValueError("sync.csv 没有数据行")
    for col in ("videoTsMs", "depthTsMs"):
        if col not in rows[0]:
            raise ValueError("sync.csv 缺少 %s（旧格式不支持）" % col)
    color = [(i, int(r["videoTsMs"])) for i, r in enumerate(rows)
             if (r.get("videoTsMs") or "").strip()]
    depth = [(i, int(r["depthTsMs"])) for i, r in enumerate(rows)
             if (r.get("depthTsMs") or "").strip()]
    return rows, color, depth


IDENTITY_ROTATION = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
DEFAULT_TRANSLATION = [0.0, 0.0, 0.0]

# 内置默认标定只覆盖 D435i 最常用的 640x480（本程序默认档位）。每台相机的
# 内参有 ±1~2% 个体差异，只能用于看趋势；有实测标定时优先用实测值。
DEFAULT_CALIB_640 = {
    "color": {"width": 640, "height": 480,
              "intrinsics": {"fx": 615.0, "fy": 615.0, "ppx": 320.0, "ppy": 240.0,
                             "model": "inverse_brown_conrady", "modelId": 2,
                             "coeffs": [0.0, 0.0, 0.0, 0.0, 0.0]}},
    "depth": {"width": 640, "height": 480, "depthScaleMPerUnit": 0.001,
              "intrinsics": {"fx": 386.5, "fy": 386.5, "ppx": 321.5, "ppy": 239.5,
                             "model": "none", "modelId": 0,
                             "coeffs": [0.0, 0.0, 0.0, 0.0, 0.0]}},
}


def default_calibration(width, height):
    if (width, height) != (640, 480):
        raise ValueError(
            "缺少 camera_info.json，且内置默认标定只覆盖 640x480（本次 %dx%d）。"
            "请用 --camera-info 指定一份同档位的标定" % (width, height))
    import copy
    return copy.deepcopy(DEFAULT_CALIB_640)


def _valid_extrinsics(e):
    try:
        r = [float(v) for v in e["rotation"]]
        t = [float(v) for v in e["translation"]]
    except (KeyError, TypeError, ValueError):
        return None
    if len(r) != 9 or len(t) != 3:
        return None
    return {"rotation": r, "translation": t}


def _invert_extrinsics(e):
    """p_to = R*p_from + t  的逆：p_from = R^T*(p_to - t)"""
    r = np.asarray(e["rotation"], dtype=np.float64).reshape(3, 3)
    t = np.asarray(e["translation"], dtype=np.float64)
    rt = r.T
    return {"rotation": rt.reshape(-1).tolist(),
            "translation": (-rt @ t).tolist()}


def load_calibration(capture_dir, override, default_wh=None):
    """返回 (cal, extrinsics_source, calib_source)。

    标定文件缺失（且没有 --camera-info）：若给了 default_wh，用内置
    D435i 640x480 默认标定继续，calib_source 标记为「内置默认标定」。

    外参缺失时的回退顺序：
      1. 有 extrinsics.depthToColor 直接用；
      2. 只有 colorToDepth → 求逆；
      3. 都没有/格式不对 → 默认单位外参（旋转=I，平移=0），并在返回的
         source 里标记，main 会打印告警。D4xx 的深彩基线约 15 mm，
         单位外参相当于不补偿这段基线（1 m 处约 9 px，3 m 处约 3 px）。
    """
    path = override or os.path.join(capture_dir, "camera_info.json")
    if not os.path.isfile(path):
        if override or default_wh is None:
            raise FileNotFoundError(
                "缺少 camera_info.json。可用 --camera-info 指定一份同档位的标定；"
                "或让程序按内置默认标定继续（仅 640x480）")
        cal = default_calibration(*default_wh)
        calib_source = "内置默认标定（640x480，缺少 camera_info.json）"
    else:
        with open(path, encoding="utf-8") as f:
            cal = json.load(f)
        calib_source = path
        for side in ("color", "depth"):
            if side not in cal or "intrinsics" not in cal[side]:
                raise ValueError("camera_info.json 缺少 %s 内参" % side)

    ex = cal.get("extrinsics") or {}
    d2c = _valid_extrinsics(ex.get("depthToColor") or {})
    if d2c is not None:
        source = "camera_info.json:depthToColor"
    else:
        c2d = _valid_extrinsics(ex.get("colorToDepth") or {})
        if c2d is not None:
            d2c = _invert_extrinsics(c2d)
            source = "camera_info.json:colorToDepth(反算)"
        else:
            d2c = {"rotation": list(IDENTITY_ROTATION),
                   "translation": list(DEFAULT_TRANSLATION)}
            source = "默认单位外参（缺少外参）"
    cal.setdefault("extrinsics", {})["depthToColor"] = d2c
    return cal, source, calib_source


def intrinsics(cal, side):
    i = cal[side]["intrinsics"]
    return (float(i["fx"]), float(i["fy"]), float(i["ppx"]), float(i["ppy"]))


# ---------------------------------------------------------------------------
# 深度 → 彩色对齐
# ---------------------------------------------------------------------------

class DepthAligner:
    """把 depth 点云投到彩色像素上，得到每帧的彩色系 Z 图（米）。

    等价于 librealsense 的 align(RS2_STREAM_COLOR)：保留最近点的 Z。
    """

    def __init__(self, cal, color_wh):
        self.cw, self.ch = color_wh
        fxd, fyd, ppxd, ppyd = intrinsics(cal, "depth")
        fxc, fyc, ppxc, ppyc = intrinsics(cal, "color")
        scale = float(cal["depth"].get("depthScaleMPerUnit", 0.001))
        self.scale = scale
        dw = int(cal["depth"]["width"])
        dh = int(cal["depth"]["height"])
        self.dw, self.dh = dw, dh
        u, v = np.meshgrid(np.arange(dw, dtype=np.float32),
                           np.arange(dh, dtype=np.float32))
        # 归一化坐标（z=1 平面）
        self.xn = (u - ppxd) / fxd
        self.yn = (v - ppyd) / fyd
        r = np.asarray(cal["extrinsics"]["depthToColor"]["rotation"],
                       dtype=np.float64).reshape(3, 3)
        t = np.asarray(cal["extrinsics"]["depthToColor"]["translation"],
                       dtype=np.float64).reshape(3)
        self.r, self.t = r, t
        # p_c = R*(z*[xn,yn,1]) + t，于是 Zc = z*a + b（a,b 逐像素预计算）
        self.a = (r[2, 0] * self.xn + r[2, 1] * self.yn + r[2, 2]).astype(np.float64)
        self.b = float(t[2])
        self.fxc, self.fyc, self.ppxc, self.ppyc = fxc, fyc, ppxc, ppyc
        self.rx = (r[0, 0] * self.xn + r[0, 1] * self.yn + r[0, 2]).astype(np.float64)
        self.ry = (r[1, 0] * self.xn + r[1, 1] * self.yn + r[1, 2]).astype(np.float64)
        self.tx, self.ty = float(t[0]), float(t[1])

    def align(self, z16):
        """z16: uint16 一维/二维数组（深度帧）。返回彩色系 Z 图（米，0=无回波）。"""
        raw = np.asarray(z16, dtype=np.float64).reshape(self.dh, self.dw)
        valid = raw > 0
        if not valid.any():
            return np.zeros((self.ch, self.cw), dtype=np.float32)
        z = raw[valid] * self.scale
        zc = self.a[valid] * z + self.b
        ok = zc > 1e-6
        if not ok.any():
            return np.zeros((self.ch, self.cw), dtype=np.float32)
        xc = self.rx[valid][ok] * z[ok] + self.tx
        yc = self.ry[valid][ok] * z[ok] + self.ty
        zc = zc[ok]
        u = np.rint(self.fxc * xc / zc + self.ppxc).astype(np.int64)
        v = np.rint(self.fyc * yc / zc + self.ppyc).astype(np.int64)
        inside = (u >= 0) & (u < self.cw) & (v >= 0) & (v < self.ch)
        if not inside.any():
            return np.zeros((self.ch, self.cw), dtype=np.float32)
        idx = v[inside] * self.cw + u[inside]
        out = np.full(self.ch * self.cw, np.inf, dtype=np.float32)
        np.minimum.at(out, idx, zc[inside].astype(np.float32))
        out[~np.isfinite(out)] = 0.0
        # 深度像素比彩色稀疏（fx_d < fx_c），正向投影会留下 1~2 px 的空洞；
        # 按邻域均值补齐，否则关节只要落在空洞上就查不到深度。
        return self._fill_holes(out.reshape(self.ch, self.cw))

    @staticmethod
    def _fill_holes(z, iters=3):
        for _ in range(iters):
            holes = z == 0
            if not holes.any():
                break
            p = np.pad(z, 1, mode="constant")
            nb = np.stack([p[:-2, 1:-1], p[2:, 1:-1],
                           p[1:-1, :-2], p[1:-1, 2:]], axis=0)
            valid = nb > 0
            cnt = valid.sum(axis=0)
            fill = holes & (cnt > 0)
            if not fill.any():
                break
            s = np.where(valid, nb, 0.0).sum(axis=0)
            z = z.copy()
            z[fill] = (s[fill] / cnt[fill]).astype(np.float32)
        return z


def read_depth_frames(path, frame_bytes, count):
    size = os.path.getsize(path)
    if frame_bytes <= 0 or size % frame_bytes:
        raise ValueError("depth.raw %d 字节无法按 %d 帧整除" % (size, count))
    if size // frame_bytes != count:
        raise ValueError("depth.raw 帧数 %d 与 sync.csv 深度行数 %d 不一致"
                         % (size // frame_bytes, count))
    data = np.memmap(path, dtype=np.uint8, mode="r")
    return data


def depth_frame_view(mem, offset_bytes, frame_bytes):
    return mem[offset_bytes:offset_bytes + frame_bytes].view("<u2")


def sample_depth(zmap, u, v, radius):
    """在 (u,v) 周围取有效深度中位数；返回 (median_m, n_valid)。"""
    h, w = zmap.shape
    x0, x1 = max(0, u - radius), min(w, u + radius + 1)
    y0, y1 = max(0, v - radius), min(h, v + radius + 1)
    if x0 >= x1 or y0 >= y1:
        return 0.0, 0
    patch = zmap[y0:y1, x0:x1]
    vals = patch[patch > 0]
    if vals.size == 0:
        return 0.0, 0
    return float(np.median(vals)), int(vals.size)


def landmark_point(name, lm, vw, vh, zmap, aligner, min_visibility, radius):
    """单个 MediaPipe 关键点 → 像素 + 相机系 XYZ。"""
    u = float(lm.x) * vw
    v = float(lm.y) * vh
    vis = float(lm.visibility) if lm.visibility is not None else 1.0
    z_m = x_m = y_m = None
    n_valid = 0
    if (zmap is not None and vis >= min_visibility
            and 0 <= u < vw and 0 <= v < vh):
        z, n_valid = sample_depth(zmap, int(round(u)), int(round(v)), radius)
        if z > 0:
            z_m = z
            x_m = (u - aligner.ppxc) * z / aligner.fxc
            y_m = (v - aligner.ppyc) * z / aligner.fyc
    return {"name": name, "u": u, "v": v, "vis": vis,
            "x": x_m, "y": y_m, "z": z_m, "mp_z": float(lm.z),
            "n_depth": n_valid}


def midpoint_point(name, a, b):
    """由两个关节派生中点；XYZ 要求两点都有值，避免单侧深度造成偏移。"""
    def mean(key):
        va, vb = a.get(key), b.get(key)
        return None if va is None or vb is None else (va + vb) / 2.0
    return {
        "name": name,
        "u": (a["u"] + b["u"]) / 2.0,
        "v": (a["v"] + b["v"]) / 2.0,
        "vis": min(a["vis"], b["vis"]),
        "x": mean("x"), "y": mean("y"), "z": mean("z"),
        "mp_z": (a["mp_z"] + b["mp_z"]) / 2.0,
        "n_depth": int(a.get("n_depth", 0)) + int(b.get("n_depth", 0)),
    }


def body_points(by_name):
    """按 BODY_JOINTS 顺序组装精简骨骼，缺失的派生关节现场计算。"""
    out = []
    for name in BODY_JOINTS:
        if name in by_name:
            out.append(by_name[name])
            continue
        a, b = BODY_DERIVED[name]
        out.append(midpoint_point(name, by_name[a], by_name[b]))
    return out


def _median_filter_nan(values, window=3):
    """对含 None 的序列做滑动中值，保留 None 空洞。"""
    if window < 3:
        return list(values)
    half = window // 2
    out = list(values)
    for i, v in enumerate(values):
        if v is None:
            continue
        vals = [x for x in values[max(0, i - half):i + half + 1]
                if x is not None]
        if len(vals) >= 2:
            out[i] = float(np.median(vals))
    return out


def _alpha(cutoff, dt):
    if cutoff <= 0:
        return 1.0
    tau = 1.0 / (2.0 * math.pi * cutoff)
    return 1.0 / (1.0 + tau / dt)


def _one_euro(values, times, min_cutoff=1.0, beta=0.5, d_cutoff=1.0):
    """One-Euro 低通：静止时强平滑，快速运动时自动放宽截止频率。"""
    out = [None] * len(values)
    x_prev = None
    dx_prev = 0.0
    t_prev = None
    for i, (v, t) in enumerate(zip(values, times)):
        if v is None:
            continue
        if x_prev is None or t_prev is None:
            x_prev, dx_prev, t_prev = float(v), 0.0, float(t)
            out[i] = float(v)
            continue
        dt = (float(t) - t_prev) / 1000.0
        if dt <= 0:
            dt = 1e-3
        if dt > 0.5:  # 长时间缺帧后重新起步，避免拖尾
            x_prev, dx_prev, t_prev = float(v), 0.0, float(t)
            out[i] = float(v)
            continue
        dx = (float(v) - x_prev) / dt
        a_d = _alpha(d_cutoff, dt)
        dx_hat = a_d * dx + (1.0 - a_d) * dx_prev
        cutoff = min_cutoff + beta * abs(dx_hat)
        a = _alpha(cutoff, dt)
        x_hat = a * float(v) + (1.0 - a) * x_prev
        out[i] = x_hat
        x_prev, dx_prev, t_prev = x_hat, dx_hat, float(t)
    return out


def smooth_frame_records(frames, names, joint_set, min_cutoff=1.0,
                         beta=0.5, d_cutoff=1.0, median=3):
    """按关节做中值 + One-Euro 平滑，再重建派生关节/骨盆相对坐标。"""
    times = [f.get("tsMs") or 0 for f in frames]
    measured = [n for n in names
                if not (joint_set == "body" and n in BODY_DERIVED)]
    for name in measured:
        xs, ys, zs = [], [], []
        for f in frames:
            j = next((p for p in (f.get("joints") or [])
                      if p.get("name") == name), None)
            if j is None or any(j.get(k) is None for k in ("x", "y", "z")):
                xs.append(None)
                ys.append(None)
                zs.append(None)
            else:
                xs.append(float(j["x"]))
                ys.append(float(j["y"]))
                zs.append(float(j["z"]))
        if median and median >= 3:
            xs = _median_filter_nan(xs, median)
            ys = _median_filter_nan(ys, median)
            zs = _median_filter_nan(zs, median)
        xs = _one_euro(xs, times, min_cutoff, beta, d_cutoff)
        ys = _one_euro(ys, times, min_cutoff, beta, d_cutoff)
        zs = _one_euro(zs, times, min_cutoff, beta, d_cutoff)
        for f, x, y, z in zip(frames, xs, ys, zs):
            j = next((p for p in (f.get("joints") or [])
                      if p.get("name") == name), None)
            if j is not None:
                j["x"], j["y"], j["z"] = x, y, z

    for f in frames:
        if not f.get("detected"):
            continue
        by_name = {j["name"]: j for j in f.get("joints") or []}
        if joint_set == "body":
            by_name["neck"] = midpoint_point(
                "neck", by_name["left_shoulder"], by_name["right_shoulder"])
            by_name["pelvis"] = midpoint_point(
                "pelvis", by_name["left_hip"], by_name["right_hip"])
            f["joints"] = [by_name[n] for n in names]
            p = by_name["pelvis"]
            root = (np.array([p["x"], p["y"], p["z"]])
                    if p["z"] is not None else None)
        else:
            l, r = by_name["left_hip"], by_name["right_hip"]
            root = (np.array([(l["x"] + r["x"]) / 2,
                              (l["y"] + r["y"]) / 2,
                              (l["z"] + r["z"]) / 2])
                    if l["z"] is not None and r["z"] is not None else None)
        f["root"] = (None if root is None else
                     [round(float(x), 4) for x in root])
        for p in f["joints"]:
            if p["z"] is not None and root is not None:
                p["xr"] = p["x"] - root[0]
                p["yr"] = p["y"] - root[1]
                p["zr"] = p["z"] - root[2]
            else:
                p["xr"] = p["yr"] = p["zr"] = None


# ---------------------------------------------------------------------------
# 主流程
# ---------------------------------------------------------------------------

def decode_rgb(jpeg):
    try:
        import cv2
        img = cv2.imdecode(np.frombuffer(jpeg, np.uint8), cv2.IMREAD_COLOR)
        if img is None:
            raise ValueError("JPEG 解码失败")
        return img[:, :, ::-1].copy()  # BGR -> RGB
    except ImportError:
        from PIL import Image
        import io
        return np.asarray(Image.open(io.BytesIO(jpeg)).convert("RGB"))


def main():
    ap = argparse.ArgumentParser(description="采集目录 → 人体 2D/3D 关节点（离线）")
    ap.add_argument("capture", help="采集目录（含 sync.csv / video.avi / depth.raw）")
    ap.add_argument("--camera-info", default=None,
                    help="camera_info.json 路径；默认读采集目录里的")
    ap.add_argument("--out", default=None, help="输出目录，默认 <采集目录>/pose3d")
    ap.add_argument("--model-complexity", type=int, default=1, choices=(0, 1, 2),
                    help="MediaPipe 模型：0 最快 1 默认 2 最准（默认 1）")
    ap.add_argument("--joint-set", choices=("body", "full"), default="body",
                    help="输出关节集：body=15 个雷达级大关节（默认），"
                         "full=MediaPipe 33 关节")
    ap.add_argument("--smooth", choices=("oneeuro", "none"), default="oneeuro",
                    help="时序平滑：oneeuro=中值+One-Euro（默认），none=不平滑")
    ap.add_argument("--smooth-median", type=int, default=3,
                    help="平滑前的中值窗口（0/1=不做，默认 3）")
    ap.add_argument("--smooth-min-cutoff", type=float, default=1.0,
                    help="One-Euro 最低截止频率 Hz（默认 1.0；越小越稳、越滞后）")
    ap.add_argument("--smooth-beta", type=float, default=0.5,
                    help="One-Euro 速度系数（默认 0.5；越大越跟手）")
    ap.add_argument("--smooth-d-cutoff", type=float, default=1.0,
                    help="One-Euro 速度低通截止 Hz（默认 1.0）")
    ap.add_argument("--min-visibility", type=float, default=0.5,
                    help="关节参与 3D/覆盖率的可见度阈值（默认 0.5）")
    ap.add_argument("--radius", type=int, default=2,
                    help="深度取样半径（像素，默认 2 即 5x5）")
    ap.add_argument("--depth-tolerance-ms", type=float, default=40.0,
                    help="彩色帧与深度帧的最大时间差（默认 40 ms）")
    ap.add_argument("--max-frames", type=int, default=0, help="只处理前 N 帧（调试）")
    ap.add_argument("--no-overlay", action="store_true", help="不写骨架叠加视频")
    ap.add_argument("--force", action="store_true", help="覆盖已有输出")
    args = ap.parse_args()

    try:
        from mediapipe import solutions as mp_solutions
    except ImportError:
        sys.exit("需要 mediapipe 的 solutions API：pip install \"mediapipe<1\"\n"
                 "（mediapipe 1.x 已移除 solutions，本工具用 0.10.x；"
                 "另需 numpy，Python 3.9~3.12）")

    cap = os.path.abspath(args.capture)
    sync_path = os.path.join(cap, "sync.csv")
    if not os.path.isfile(sync_path):
        sys.exit("不是采集目录（缺 sync.csv）：%s" % cap)
    rows, color_frames, depth_frames = read_sync(sync_path)
    if not color_frames:
        sys.exit("sync.csv 没有视频帧（videoTsMs 全空）")

    video_path = os.path.join(cap, "video.avi")
    if not os.path.isfile(video_path):
        sys.exit("缺少 video.avi")
    try:
        vw, vh, jpegs = parse_avi(video_path)
    except ValueError as e:
        sys.exit("reading video.avi: %s" % e)
    if len(jpegs) != len(color_frames):
        sys.exit("video.avi 帧数 %d 与 sync.csv 视频行数 %d 不一致"
                 % (len(jpegs), len(color_frames)))

    try:
        cal, ex_source, cal_source = load_calibration(cap, args.camera_info,
                                                      (vw, vh))
    except (OSError, ValueError, KeyError) as e:
        sys.exit("相机标定不可用：%s" % e)
    if cal_source.startswith("内置默认标定"):
        print("警告：该采集没有相机标定，按内置 D435i 640x480 默认标定处理。"
              "每台相机的内参与默认值有 ±1~2%% 差异，3D 绝对尺度/对齐精度只能看"
              "趋势；需要精确结果请用新版程序重采（会自动写 camera_info.json），"
              "或用 --camera-info 指定实测标定")
    if not ex_source.startswith("camera_info.json:depthToColor"):
        print("警告：外参来源为「%s」。默认单位外参不补偿 D4xx 约 15 mm 的"
              "深彩基线（1 m 处约 9 px、3 m 处约 3 px），近距离/边缘关节"
              "的 3D 误差会略大；有实测外参时请补充到 camera_info.json"
              % ex_source)
    cw, ch = int(cal["color"]["width"]), int(cal["color"]["height"])
    if (vw, vh) != (cw, ch):
        print("警告：video.avi 为 %dx%d，但标定彩色为 %dx%d（继续，按画面尺寸取样）"
              % (vw, vh, cw, ch))

    depth_path = os.path.join(cap, "depth.raw")
    if not os.path.isfile(depth_path):
        sys.exit("缺少 depth.raw（米制 3D 需要深度）")
    dw, dh = int(cal["depth"]["width"]), int(cal["depth"]["height"])
    frame_bytes = dw * dh * 2
    depth_count = len(depth_frames)
    try:
        depth_mem = read_depth_frames(depth_path, frame_bytes, depth_count)
    except ValueError as e:
        sys.exit(str(e))
    depth_ts = [ts for _, ts in depth_frames]

    out_dir = os.path.abspath(args.out or os.path.join(cap, "pose3d"))
    os.makedirs(out_dir, exist_ok=True)
    csv_path = os.path.join(out_dir, "pose3d.csv")
    json_path = os.path.join(out_dir, "pose3d.json")
    vid_path = os.path.join(out_dir, "pose_overlay.avi")
    if not args.force:
        for p in (csv_path, json_path, vid_path):
            if os.path.exists(p):
                sys.exit("输出已存在（加 --force 覆盖）：%s" % p)

    aligner = DepthAligner(cal, (vw, vh))
    pose = mp_solutions.pose.Pose(
        static_image_mode=False, model_complexity=args.model_complexity,
        enable_segmentation=False, min_detection_confidence=0.5,
        min_tracking_confidence=0.5)
    out_names = BODY_JOINTS if args.joint_set == "body" else JOINTS
    if args.joint_set == "body":
        name_to_idx = {name: i for i, name in enumerate(out_names)}
        connections = [(name_to_idx[a], name_to_idx[b])
                       for a, b in BODY_CONNECTIONS]
    else:
        connections = [tuple(c) for c in mp_solutions.pose.POSE_CONNECTIONS]

    writer = None
    if not args.no_overlay:
        try:
            import cv2
            dt = [b - a for a, b in zip([t for _, t in color_frames],
                                        [t for _, t in color_frames][1:]) if b > a]
            fps = 1000.0 / (sum(dt) / len(dt)) if dt else 15.0
            fps = min(max(fps, 1.0), 60.0)
            writer = cv2.VideoWriter(vid_path, cv2.VideoWriter_fourcc(*"MJPG"),
                                     fps, (vw, vh))
            if not writer.isOpened():
                print("警告：OpenCV 无法写 AVI，跳过叠加视频")
                writer = None
        except ImportError:
            print("警告：没有 cv2，跳过叠加视频")

    limit = len(color_frames)
    if args.max_frames > 0:
        limit = min(limit, args.max_frames)
    frame_records = []
    csv_rows = []
    detected_frames = 0
    depth_hits = 0
    depth_misses = 0
    joint_total = 0
    joint_depth = 0
    align_valid_ratio = []
    last_di = -1
    last_zmap = None
    t_start = time.time()

    for k in range(limit):
        row_idx, ts_ms = color_frames[k]
        rgb = decode_rgb(jpegs[k])
        # 深度就近匹配（同一对齐单元通常两路都在，但不能假设）
        j = bisect.bisect_left(depth_ts, ts_ms)
        best = None
        for cand in (j - 1, j):
            if 0 <= cand < len(depth_ts):
                d = abs(depth_ts[cand] - ts_ms)
                if d <= args.depth_tolerance_ms and (best is None or d < best[1]):
                    best = (cand, d)
        zmap = None
        depth_ts_used = None
        if best is not None:
            di = best[0]
            if di != last_di:
                z16 = depth_frame_view(depth_mem, di * frame_bytes, frame_bytes)
                last_zmap = aligner.align(z16)
                last_di = di
            zmap = last_zmap
            depth_ts_used = depth_ts[di]
            align_valid_ratio.append(float((zmap > 0).mean()))

        res = pose.process(rgb)
        lms = res.pose_landmarks.landmark if res.pose_landmarks else None
        joints = []
        pts = []
        if lms is not None:
            detected_frames += 1
            lm_by_name = dict(zip(JOINTS, lms))
            if args.joint_set == "body":
                by_name = {
                    name: landmark_point(name, lm_by_name[src], vw, vh,
                                         zmap, aligner, args.min_visibility,
                                         args.radius)
                    for name, src in BODY_SOURCE.items()
                }
                pts = body_points(by_name)
            else:
                pts = [landmark_point(name, lm, vw, vh, zmap, aligner,
                                      args.min_visibility, args.radius)
                       for name, lm in zip(JOINTS, lms)]
                by_name = {p["name"]: p for p in pts}
            for p in pts:
                if p["vis"] >= args.min_visibility:
                    joint_total += 1
                    if p["z"] is not None:
                        joint_depth += 1
                if p["z"] is None:
                    depth_misses += 1
                else:
                    depth_hits += 1
            # 骨盆中心与相对坐标
            if args.joint_set == "body":
                pelvis = pts[out_names.index("pelvis")]
                root = (None if pelvis["z"] is None else
                        np.array([pelvis["x"], pelvis["y"], pelvis["z"]]))
            else:
                hip_l, hip_r = by_name["left_hip"], by_name["right_hip"]
                if hip_l["z"] is not None and hip_r["z"] is not None:
                    root = np.array([(hip_l["x"] + hip_r["x"]) / 2,
                                     (hip_l["y"] + hip_r["y"]) / 2,
                                     (hip_l["z"] + hip_r["z"]) / 2])
                else:
                    root = None
            for p in pts:
                if p["z"] is not None and root is not None:
                    p["xr"] = p["x"] - root[0]
                    p["yr"] = p["y"] - root[1]
                    p["zr"] = p["z"] - root[2]
                else:
                    p["xr"] = p["yr"] = p["zr"] = None
            joints = pts
            frame_records.append({
                "frame": k, "tsMs": ts_ms,
                "depthTsMs": depth_ts_used,
                "detected": True,
                "root": None if root is None else [round(float(x), 4) for x in root],
                "joints": joints,
            })
        else:
            frame_records.append({"frame": k, "tsMs": ts_ms,
                                  "depthTsMs": depth_ts_used,
                                  "detected": False, "root": None, "joints": []})

        if writer is not None and lms is not None:
            frame = overlay_frame(rgb, pts if lms else [], connections,
                                  vw, vh, k, ts_ms)
            writer.write(frame)
        elif writer is not None:
            writer.write(rgb[:, :, ::-1].copy())  # RGB -> BGR

        if (k + 1) % 20 == 0 or k + 1 == limit:
            print("  %d/%d 帧  检出 %d  3D 覆盖 %d/%d"
                  % (k + 1, limit, detected_frames, joint_depth, joint_total))

    pose.close()
    if writer is not None:
        writer.release()

    if args.smooth != "none":
        smooth_frame_records(
            frame_records, out_names, args.joint_set,
            min_cutoff=args.smooth_min_cutoff, beta=args.smooth_beta,
            d_cutoff=args.smooth_d_cutoff, median=args.smooth_median)

    csv_rows = []
    for f in frame_records:
        if not f.get("detected"):
            continue
        for idx, p in enumerate(f.get("joints") or []):
            csv_rows.append([
                f["frame"], f["tsMs"], idx, p["name"],
                "%.2f" % p["u"], "%.2f" % p["v"], "%.3f" % p["vis"],
                "" if p.get("z") is None else "%.4f" % p["z"],
                "" if p.get("x") is None else "%.4f" % p["x"],
                "" if p.get("y") is None else "%.4f" % p["y"],
                "" if p.get("xr") is None else "%.4f" % p["xr"],
                "" if p.get("yr") is None else "%.4f" % p["yr"],
                "" if p.get("zr") is None else "%.4f" % p["zr"],
                0 if p.get("z") is None else 1, p.get("n_depth", 0)])

    with open(csv_path, "w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(["frame", "tsMs", "jointIndex", "joint",
                    "u_px", "v_px", "visibility",
                    "z_m", "x_m", "y_m", "x_rel_m", "y_rel_m", "z_rel_m",
                    "has_depth", "n_depth_px"])
        w.writerows(csv_rows)
    with open(json_path, "w", encoding="utf-8") as f:
        json.dump({"capture": cap,
                   "jointSet": args.joint_set,
                   "joints": out_names,
                   "frames": frame_records}, f, ensure_ascii=False, indent=1)

    align_mean = (sum(align_valid_ratio) / len(align_valid_ratio)
                  if align_valid_ratio else 0.0)
    info = {
        "capture": cap,
        "createdAt": time.strftime("%Y-%m-%d %H:%M:%S"),
        "args": vars(args),
        "jointSet": args.joint_set,
        "outputJoints": out_names,
        "smoothing": {
            "type": args.smooth,
            "median": args.smooth_median,
            "minCutoffHz": args.smooth_min_cutoff,
            "beta": args.smooth_beta,
            "dCutoffHz": args.smooth_d_cutoff,
        },
        "mediapipeModelComplexity": args.model_complexity,
        "colorIntrinsics": cal["color"]["intrinsics"],
        "depthIntrinsics": cal["depth"]["intrinsics"],
        "depthScaleMPerUnit": cal["depth"].get("depthScaleMPerUnit"),
        "calibrationSource": cal_source,
        "extrinsicsSource": ex_source,
        "extrinsicsDepthToColorUsed": cal.get("extrinsics", {}).get("depthToColor"),
        "frames": limit,
        "detectedFrames": detected_frames,
        "alignedDepthCoverage": round(align_mean, 4),
        "joint3dRate": round(joint_depth / joint_total, 4) if joint_total else 0.0,
        "elapsedSec": round(time.time() - t_start, 1),
    }
    with open(os.path.join(out_dir, "run_info.json"), "w", encoding="utf-8") as f:
        json.dump(info, f, ensure_ascii=False, indent=1)

    print("输出: %s" % out_dir)
    print("  帧 %d | 检出 %d (%.1f%%) | 深度对齐覆盖 %.1f%% | 关节 3D 率 %.1f%%"
          % (limit, detected_frames, 100.0 * detected_frames / max(limit, 1),
             100.0 * align_mean, 100.0 * (joint_depth / joint_total if joint_total else 0)))
    print("  pose3d.csv / pose3d.json%s" % ("" if writer is None else " / pose_overlay.avi"))
    if align_mean < 0.35 and align_valid_ratio:
        print("警告：深度对齐覆盖率偏低，检查 camera_info.json 的档位/内外参是否与该批数据一致")


def overlay_frame(rgb, pts, connections, w, h, frame_idx, ts_ms):
    import cv2
    img = cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR)
    vis_min = 0.5
    for a, b in connections:
        pa, pb = pts[a], pts[b]
        if pa["vis"] >= vis_min and pb["vis"] >= vis_min:
            cv2.line(img, (int(pa["u"]), int(pa["v"])),
                     (int(pb["u"]), int(pb["v"])), (0, 255, 0), 2, cv2.LINE_AA)
    for p in pts:
        if p["vis"] >= vis_min:
            color = (0, 200, 255) if p["z"] is None else (0, 0, 255)
            cv2.circle(img, (int(p["u"]), int(p["v"])), 3, color, -1, cv2.LINE_AA)
    by_name = {p["name"]: p for p in pts}
    pelvis = by_name.get("pelvis")
    if pelvis is not None and pelvis["z"] is not None:
        root = pelvis["z"]
    else:
        hip_l, hip_r = by_name.get("left_hip"), by_name.get("right_hip")
        root = (None if (hip_l is None or hip_r is None
                         or hip_l["z"] is None or hip_r["z"] is None)
                else (hip_l["z"] + hip_r["z"]) / 2)
    text = "frame %d  t=%d" % (frame_idx, ts_ms)
    if root is not None:
        text += "  pelvis Z=%.2f m" % root
    cv2.putText(img, text, (8, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.6,
                (255, 255, 255), 2, cv2.LINE_AA)
    cv2.putText(img, text, (8, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.6,
                (0, 0, 0), 1, cv2.LINE_AA)
    return img


if __name__ == "__main__":
    main()
