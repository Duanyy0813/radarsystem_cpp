#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""3D 显示 pose3d_offline.py 产出的骨骼（相机坐标系 / 骨盆坐标系）。

输入：<采集目录>/pose3d/pose3d.json（也可以用 --json 直接指定文件）。
默认只画 15 个雷达级大关节；旧的全关节 JSON 也能直接读，查看时再精简。
只依赖 numpy + matplotlib（不需要 mediapipe）。

用法：
  python tools/pose/pose3d_view.py <采集目录>
  python tools/pose/pose3d_view.py <采集目录> --frame 40
  python tools/pose/pose3d_view.py <采集目录> --play
  python tools/pose/pose3d_view.py <采集目录> --root
  python tools/pose/pose3d_view.py <采集目录> --joint-set full
  python tools/pose/pose3d_view.py <采集目录> --save-frames out/skel
  python tools/pose/pose3d_view.py <采集目录> --gif out/skeleton.gif --fps 15

说明：
  · 交互窗口默认停在第 1 个有 3D 关节的帧；--play 自动循环播放，
    空格暂停/继续，←/→ 逐帧；拖动底部滑条也可逐帧；
  · 数据坐标 X 右、Y 下、Z 前；绘图显示为 X 右、Y 前、Z 上；
  · --root 以骨盆为原点；
  · 深度缺失（has_depth=0）的关节不画。
"""
import argparse
import json
import os
import sys

try:
    import numpy as np
except ImportError:
    sys.exit("需要 numpy：pip install numpy")

try:
    from pose3d_offline import (
        JOINTS, BODY_JOINTS, BODY_SOURCE, BODY_DERIVED, BODY_CONNECTIONS,
    )
except ImportError:
    sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
    from pose3d_offline import (
        JOINTS, BODY_JOINTS, BODY_SOURCE, BODY_DERIVED, BODY_CONNECTIONS,
    )

# MediaPipe Pose 的 33 关节连线
FULL_CONNECTIONS = [
    (0, 1), (1, 2), (2, 3), (3, 7), (0, 4), (4, 5), (5, 6), (6, 8),
    (9, 10), (11, 12), (11, 13), (13, 15), (15, 17), (15, 19), (15, 21),
    (17, 19), (12, 14), (14, 16), (16, 18), (16, 20), (16, 22), (18, 20),
    (11, 23), (12, 24), (23, 24),
    (23, 25), (25, 27), (27, 29), (27, 31), (29, 31),
    (24, 26), (26, 28), (28, 30), (28, 32), (30, 32),
]
FULL_NAME_CONNECTIONS = [(JOINTS[a], JOINTS[b]) for a, b in FULL_CONNECTIONS]


def load_frames(path):
    with open(path, encoding="utf-8") as f:
        data = json.load(f)
    frames = data.get("frames") or []
    if not frames:
        raise ValueError("pose3d.json 没有 frames（先运行 pose3d_offline.py）")
    return data, frames


def _joint_map(frame):
    return {j.get("name"): j for j in frame.get("joints") or []
            if j.get("name")}


def _mid(a, b, name):
    def mean(key):
        va, vb = a.get(key), b.get(key)
        return None if va is None or vb is None else (va + vb) / 2.0
    return {
        "name": name,
        "u": (a["u"] + b["u"]) / 2.0,
        "v": (a["v"] + b["v"]) / 2.0,
        "vis": min(a["vis"], b["vis"]),
        "x": mean("x"), "y": mean("y"), "z": mean("z"),
        "n_depth": int(a.get("n_depth", 0)) + int(b.get("n_depth", 0)),
    }


def body_map(frame):
    """把全关节或精简关节 JSON 统一成 BODY_JOINTS 所需的字典。"""
    src = _joint_map(frame)
    out = {}
    for name, source in BODY_SOURCE.items():
        j = src.get(name) or src.get(source)
        if j is not None:
            out[name] = j
    for name, (a, b) in BODY_DERIVED.items():
        if name in src:
            out[name] = src[name]
        elif a in out and b in out:
            out[name] = _mid(out[a], out[b], name)
    return out


def _hip_xyz(jmap):
    l, r = jmap.get("left_hip"), jmap.get("right_hip")
    if (l is not None and r is not None
            and l.get("z") is not None and r.get("z") is not None):
        return np.array([(l["x"] + r["x"]) / 2,
                         (l["y"] + r["y"]) / 2,
                         (l["z"] + r["z"]) / 2])
    p = jmap.get("pelvis")
    if p is not None and p.get("z") is not None:
        return np.array([p["x"], p["y"], p["z"]])
    return None


def frame_points(frame, names, mode, root_mode):
    """返回 N×3 数组（显示坐标：X 右、Y 上、Z 前），缺失关节为 NaN。"""
    jmap = body_map(frame) if mode == "body" else _joint_map(frame)
    root = _hip_xyz(jmap) if root_mode else None
    pts = np.full((len(names), 3), np.nan)
    for i, name in enumerate(names):
        j = jmap.get(name)
        if j is None or j.get("z") is None:
            continue
        x, y, z = j.get("x"), j.get("y"), j.get("z")
        if x is None or y is None:
            continue
        if root is not None:
            x, y, z = x - root[0], y - root[1], z - root[2]
        pts[i] = (x, -y, z)
    return pts


def connections_for(names, mode):
    pairs = BODY_CONNECTIONS if mode == "body" else FULL_NAME_CONNECTIONS
    idx = {name: i for i, name in enumerate(names)}
    return [(idx[a], idx[b]) for a, b in pairs if a in idx and b in idx]


def has_root(frames, mode):
    for f in frames:
        jmap = body_map(f) if mode == "body" else _joint_map(f)
        if _hip_xyz(jmap) is not None:
            return True
    return False


def global_limits(frames, names, mode, root_mode, limit_frames):
    lo = np.array([np.inf, np.inf, np.inf])
    hi = np.array([-np.inf, -np.inf, -np.inf])
    for f in frames[:limit_frames] if limit_frames else frames:
        pts = frame_points(f, names, mode, root_mode)
        good = pts[~np.isnan(pts).any(axis=1)]
        if good.size:
            lo = np.minimum(lo, good.min(axis=0))
            hi = np.maximum(hi, good.max(axis=0))
    if not np.isfinite(lo).all():
        return None
    if root_mode:
        center = np.zeros(3)
        span = 1.8
    else:
        center = (lo + hi) / 2
        span = max(float((hi - lo).max()), 0.8) * 1.1
    half = span / 2
    return center - half, center + half


def draw(ax, pts, title, lims, connections):
    ax.clear()
    # frame_points 的显示坐标是 (X 右, Y 上, Z 前)；matplotlib 的 Z 轴
    # 恒为竖直方向，因此绘图时把「身高」Y 换到 Z：(X 右, Z 前, Y 上)。
    plot = np.column_stack([pts[:, 0], pts[:, 2], pts[:, 1]])
    ax.set_xlim(lims[0][0], lims[1][0])
    ax.set_ylim(lims[0][2], lims[1][2])
    ax.set_zlim(lims[0][1], lims[1][1])
    ax.set_xlabel("X right (m)")
    ax.set_ylabel("Y forward (m)")
    ax.set_zlabel("Z up (m)")
    ax.set_box_aspect((1, 1, 1))
    ax.view_init(elev=18, azim=-68)
    ax.grid(True, alpha=0.3)
    ok = ~np.isnan(plot).any(axis=1)
    for a, b in connections:
        if ok[a] and ok[b]:
            ax.plot([plot[a, 0], plot[b, 0]], [plot[a, 1], plot[b, 1]],
                    [plot[a, 2], plot[b, 2]], "-", color="#2ca02c", lw=2.5,
                    solid_capstyle="round")
    if ok.any():
        ax.scatter(plot[ok, 0], plot[ok, 1], plot[ok, 2], c="#d62728", s=14,
                   depthshade=False)
    ax.set_title(title, fontsize=10)


def frame_title(frame, pts, root_mode, pelvis_idx, hip_idx):
    text = "frame %d  t=%s" % (frame.get("frame", -1), frame.get("tsMs", "?"))
    if not root_mode:
        z = None
        if pelvis_idx is not None and not np.isnan(pts[pelvis_idx]).any():
            z = float(pts[pelvis_idx, 2])
        elif len(hip_idx) == 2:
            a, b = pts[hip_idx[0]], pts[hip_idx[1]]
            if not np.isnan(a).any() and not np.isnan(b).any():
                z = float((a[2] + b[2]) / 2)
        if z is not None:
            text += "  pelvis Z=%.2f m" % z
    if np.isnan(pts).all():
        text += "  (no 3D joints)"
    return text


def main():
    ap = argparse.ArgumentParser(description="pose3d.json 的 3D 骨架查看")
    ap.add_argument("capture", nargs="?", default=None,
                    help="采集目录（默认读 <目录>/pose3d/pose3d.json）")
    ap.add_argument("--json", default=None, help="直接指定 pose3d.json")
    ap.add_argument("--joint-set", choices=("body", "full"), default="body",
                    help="显示关节集：body=15 个大关节（默认），full=33 关节")
    ap.add_argument("--root", action="store_true",
                    help="以骨盆为原点（默认相机坐标系）")
    ap.add_argument("--frame", type=int, default=None,
                    help="只渲染第 N 帧（配合 --png）")
    ap.add_argument("--png", default=None,
                    help="单帧输出路径（默认 <pose3d>/skeleton_<N>.png）")
    ap.add_argument("--save-frames", default=None,
                    help="逐帧输出 PNG 到该目录")
    ap.add_argument("--gif", default=None, help="输出 GIF 动图")
    ap.add_argument("--play", action="store_true",
                    help="打开窗口后自动连续播放（空格暂停/继续）")
    ap.add_argument("--fps", type=float, default=15.0,
                    help="播放/GIF 帧率（默认 15）")
    ap.add_argument("--stride", type=int, default=1, help="每隔 N 帧取一帧")
    ap.add_argument("--max-frames", type=int, default=0, help="最多处理 N 帧")
    args = ap.parse_args()

    if args.json:
        json_path = os.path.abspath(args.json)
    elif args.capture:
        json_path = os.path.join(os.path.abspath(args.capture), "pose3d",
                                 "pose3d.json")
    else:
        ap.error("需要采集目录或 --json")
    if not os.path.isfile(json_path):
        sys.exit("找不到 %s（先运行 tools\\pose\\pose3d_offline.py）" % json_path)

    try:
        data, frames = load_frames(json_path)
    except (OSError, ValueError) as e:
        sys.exit("读取失败：%s" % e)

    mode = args.joint_set
    if mode == "body":
        names = list(BODY_JOINTS)
    else:
        names = list(data.get("joints") or JOINTS)
        if "nose" not in names:
            print("提示：该 JSON 是精简关节集，忽略 --joint-set full，按 body 显示")
            mode = "body"
            names = list(BODY_JOINTS)
    connections = connections_for(names, mode)
    root_mode = args.root
    if root_mode and not has_root(frames, mode):
        sys.exit("该 pose3d.json 没有骨盆/髋部 3D 坐标，去掉 --root 用相机坐标系")
    pelvis_idx = names.index("pelvis") if "pelvis" in names else None
    hip_idx = [names.index(n) for n in ("left_hip", "right_hip")
               if n in names]

    limit = args.max_frames if args.max_frames > 0 else 0
    if limit:
        frames = frames[:limit]
    n = len(frames)
    if n == 0:
        sys.exit("没有可显示的帧")
    stride = max(1, args.stride)
    valid = [i for i in range(n)
             if np.isfinite(frame_points(frames[i], names, mode,
                                         root_mode)).any()]
    if not valid:
        sys.exit("所有帧都没有米制 3D 关节（检查 camera_info.json / 深度数据）")
    valid_set = set(valid)
    indices = [i for i in range(0, n, stride) if i in valid_set]

    lims = global_limits(frames, names, mode, root_mode, 0)
    if lims is None:
        sys.exit("所有帧都没有米制 3D 关节（检查 camera_info.json / 深度数据）")

    # 保存模式下不打开窗口；交互模式需要 GUI 后端
    headless = bool(args.save_frames or args.gif or args.frame is not None)
    if headless:
        import matplotlib
        matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    fig = plt.figure(figsize=(7, 6.5))
    ax = fig.add_subplot(111, projection="3d")
    fig.subplots_adjust(bottom=0.12)

    def render(i):
        pts = frame_points(frames[i], names, mode, root_mode)
        draw(ax, pts, frame_title(frames[i], pts, root_mode, pelvis_idx, hip_idx),
             lims, connections)
        return pts

    if args.save_frames:
        out_dir = os.path.abspath(args.save_frames)
        os.makedirs(out_dir, exist_ok=True)
        for i in indices:
            render(i)
            p = os.path.join(out_dir, "skeleton_%05d.png" % i)
            fig.savefig(p, dpi=120)
            if (i // stride) % 20 == 0:
                print("  帧 %d/%d" % (i, n))
        print("已输出 %d 张 PNG 到 %s" % (len(indices), out_dir))
        return

    if args.gif:
        from matplotlib.animation import FuncAnimation, PillowWriter
        anim = FuncAnimation(fig, lambda i: [render(i)],
                             frames=indices, interval=1000.0 / max(args.fps, 1.0))
        out = os.path.abspath(args.gif)
        os.makedirs(os.path.dirname(out) or ".", exist_ok=True)
        anim.save(out, writer=PillowWriter(fps=max(args.fps, 1.0)))
        print("已输出 %s（%d 帧 @ %.1f fps）" % (out, len(indices), args.fps))
        return

    if args.frame is not None:
        idx = min(max(0, args.frame), n - 1)
        render(idx)
        out = args.png
        if not out:
            out = os.path.join(os.path.dirname(json_path), "skeleton_%05d.png" % idx)
        fig.savefig(out, dpi=140)
        print("已输出 %s（%d 关节）" % (out, len(names)))
        return

    # 交互：底部滑条逐帧；空格连续播放/暂停
    from matplotlib.widgets import Slider
    start = valid[0]
    render(start)
    ax_slider = fig.add_axes([0.15, 0.03, 0.7, 0.03])
    slider = Slider(ax_slider, "frame", 0, n - 1, valinit=start, valstep=1)

    def on_slide(val):
        render(int(val))

    slider.on_changed(on_slide)

    state = {"playing": bool(args.play)}
    timer = fig.canvas.new_timer(
        interval=max(30, int(1000.0 / max(args.fps, 1.0))))

    def advance():
        if not state["playing"]:
            return
        cur = int(slider.val)
        nxt = next((i for i in valid if i > cur), valid[0])
        slider.set_val(nxt)

    timer.add_callback(advance)

    def set_play(on):
        state["playing"] = bool(on)
        if state["playing"]:
            timer.start()
        else:
            timer.stop()

    def on_key(event):
        if event.key == " ":
            set_play(not state["playing"])
        elif event.key == "right":
            set_play(False)
            slider.set_val(min(n - 1, int(slider.val) + 1))
        elif event.key == "left":
            set_play(False)
            slider.set_val(max(0, int(slider.val) - 1))

    fig.canvas.mpl_connect("key_press_event", on_key)
    fig.canvas.mpl_connect("close_event", lambda _event: timer.stop())
    if state["playing"]:
        timer.start()
    print("总帧数 %d；%d 关节；空格 播放/暂停，←/→ 逐帧，关闭窗口退出"
          % (n, len(names)))
    plt.show()


if __name__ == "__main__":
    sys.exit(main())