#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""3D 显示 pose3d_offline.py 产出的骨骼（相机坐标系 / 骨盆坐标系）。

输入：<采集目录>/pose3d/pose3d.json（也可以用 --json 直接指定文件）。
只依赖 numpy + matplotlib（不需要 mediapipe；关节名称与骨架连线复用
pose3d_offline 里的定义）。

用法（Python 3.10+，先装依赖：pip install -r tools\\pose\\requirements-pose3d.txt）：
  python tools\\pose\\pose3d_view.py <采集目录>
  python tools\\pose\\pose3d_view.py <采集目录> --frame 40
  python tools\\pose\\pose3d_view.py <采集目录> --root
  python tools\\pose\\pose3d_view.py <采集目录> --save-frames out\\skel
  python tools\\pose\\pose3d_view.py <采集目录> --gif out\\skeleton.gif --fps 15

说明：
  · 默认相机坐标系：X 向右、Y 向上显示（原始数据 Y 向下，绘图时取反）、
    Z 向前（深度方向）；
  · --root 以骨盆为原点（需要左右髋可见，否则提示改用默认模式）；
  · 深度缺失（pose3d.csv 里 has_depth=0）的关节不画；
  · 交互模式用底部滑条逐帧看；无界面环境用 --save-frames / --gif。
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
    from pose3d_offline import JOINTS
except ImportError:  # 允许从其他目录用绝对路径运行
    sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
    from pose3d_offline import JOINTS

# MediaPipe Pose 的 33 关节连线（与采集时的 2D 骨架一致）
CONNECTIONS = [
    (0, 1), (1, 2), (2, 3), (3, 7), (0, 4), (4, 5), (5, 6), (6, 8),
    (9, 10), (11, 12), (11, 13), (13, 15), (15, 17), (15, 19), (15, 21),
    (17, 19), (12, 14), (14, 16), (16, 18), (16, 20), (16, 22), (18, 20),
    (11, 23), (12, 24), (23, 24),
    (23, 25), (25, 27), (27, 29), (27, 31), (29, 31),
    (24, 26), (26, 28), (28, 30), (28, 32), (30, 32),
]
L_HIP, R_HIP = 23, 24


def load_frames(path):
    with open(path, encoding="utf-8") as f:
        data = json.load(f)
    frames = data.get("frames") or []
    if not frames:
        raise ValueError("pose3d.json 没有 frames（先运行 pose3d_offline.py）")
    return data, frames


def frame_points(frame, root_mode):
    """返回 33x3 数组（显示坐标：X 右、Y 上、Z 前），缺失关节为 NaN。"""
    pts = np.full((len(JOINTS), 3), np.nan)
    for i, j in enumerate(frame.get("joints") or []):
        if i >= len(JOINTS):
            break
        if root_mode:
            vals = (j.get("xr"), j.get("yr"), j.get("zr"))
        else:
            vals = (j.get("x"), j.get("y"), j.get("z"))
        if any(v is None for v in vals):
            continue
        pts[i] = (float(vals[0]), -float(vals[1]), float(vals[2]))
    return pts


def has_root(frames):
    for f in frames:
        js = f.get("joints") or []
        if len(js) > max(L_HIP, R_HIP):
            a, b = js[L_HIP], js[R_HIP]
            if a.get("zr") is not None or b.get("zr") is not None:
                return True
    return False


def global_limits(frames, root_mode, limit_frames):
    lo = np.array([np.inf, np.inf, np.inf])
    hi = np.array([-np.inf, -np.inf, -np.inf])
    for f in frames[:limit_frames] if limit_frames else frames:
        pts = frame_points(f, root_mode)
        good = pts[~np.isnan(pts).any(axis=1)]
        if good.size:
            lo = np.minimum(lo, good.min(axis=0))
            hi = np.maximum(hi, good.max(axis=0))
    if not np.isfinite(lo).all():
        return None
    if root_mode:
        # 骨盆系：固定 ±0.9 m，真实比例
        span = 1.8
        center = np.zeros(3)
    else:
        center = (lo + hi) / 2
        span = max(float((hi - lo).max()), 0.8) * 1.1
    half = span / 2
    return center - half, center + half


def draw(ax, pts, title, lims):
    ax.clear()
    ax.set_xlim(lims[0][0], lims[1][0])
    ax.set_ylim(lims[0][1], lims[1][1])
    ax.set_zlim(lims[0][2], lims[1][2])
    ax.set_xlabel("X right (m)")
    ax.set_ylabel("Y up (m)")
    ax.set_zlabel("Z forward (m)")
    ax.set_box_aspect((1, 1, 1))
    ax.view_init(elev=18, azim=-68)
    ax.grid(True, alpha=0.3)
    ok = ~np.isnan(pts).any(axis=1)
    for a, b in CONNECTIONS:
        if ok[a] and ok[b]:
            ax.plot([pts[a, 0], pts[b, 0]], [pts[a, 1], pts[b, 1]],
                    [pts[a, 2], pts[b, 2]], "-", color="#2ca02c", lw=2.5,
                    solid_capstyle="round")
    if ok.any():
        ax.scatter(pts[ok, 0], pts[ok, 1], pts[ok, 2], c="#d62728", s=14,
                   depthshade=False)
    ax.set_title(title, fontsize=10)


def frame_title(frame, pts, root_mode):
    text = "frame %d  t=%s" % (frame.get("frame", -1), frame.get("tsMs", "?"))
    if not root_mode:
        hips = pts[[L_HIP, R_HIP]]
        hips = hips[~np.isnan(hips).any(axis=1)]
        if len(hips):
            z = float(np.mean(hips[:, 2]))
            text += "  pelvis Z=%.2f m" % z
    if np.isnan(pts).all():
        text += "  (no 3D joints)"
    return text


def main():
    ap = argparse.ArgumentParser(description="pose3d.json 的 3D 骨架查看")
    ap.add_argument("capture", nargs="?", default=None,
                    help="采集目录（默认读 <目录>/pose3d/pose3d.json）")
    ap.add_argument("--json", default=None, help="直接指定 pose3d.json")
    ap.add_argument("--root", action="store_true",
                    help="以骨盆为原点（默认相机坐标系）")
    ap.add_argument("--frame", type=int, default=None,
                    help="只渲染第 N 帧（配合 --png）")
    ap.add_argument("--png", default=None,
                    help="单帧输出路径（默认 <pose3d>/skeleton_<N>.png）")
    ap.add_argument("--save-frames", default=None,
                    help="逐帧输出 PNG 到该目录")
    ap.add_argument("--gif", default=None, help="输出 GIF 动图")
    ap.add_argument("--fps", type=float, default=15.0, help="GIF 帧率（默认 15）")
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
    root_mode = args.root
    if root_mode and not has_root(frames):
        sys.exit("该 pose3d.json 没有骨盆相对坐标（髋部不可见？），去掉 --root 用相机坐标系")

    limit = args.max_frames if args.max_frames > 0 else 0
    if limit:
        frames = frames[:limit]
    n = len(frames)
    if n == 0:
        sys.exit("没有可显示的帧")
    stride = max(1, args.stride)
    indices = list(range(0, n, stride))

    lims = global_limits(frames, root_mode, 0)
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
        pts = frame_points(frames[i], root_mode)
        draw(ax, pts, frame_title(frames[i], pts, root_mode), lims)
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
        print("已输出 %s" % out)
        return

    # 交互：底部滑条逐帧；方向键也能翻帧
    from matplotlib.widgets import Slider
    render(0)
    ax_slider = fig.add_axes([0.15, 0.03, 0.7, 0.03])
    slider = Slider(ax_slider, "frame", 0, n - 1, valinit=0, valstep=1)

    def on_slide(val):
        render(int(val))

    slider.on_changed(on_slide)

    def on_key(event):
        if event.key == "right":
            slider.set_val(min(n - 1, slider.val + 1))
        elif event.key == "left":
            slider.set_val(max(0, slider.val - 1))

    fig.canvas.mpl_connect("key_press_event", on_key)
    print("总帧数 %d；拖动滑条或用 ←/→ 翻帧，关闭窗口退出" % n)
    plt.show()


if __name__ == "__main__":
    main()