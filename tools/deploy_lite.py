#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""生成 RadarSystemLite 的最小发布包（只带真正会被加载的文件）。

windeployqt 按「Qt 模块」拷贝依赖，会把整个 FFmpeg 编解码器树（x265/aom/
rav1e/SVT-AV1/x264/jxl/rsvg/gnutls/icu…）一起带进来 —— 那是 QMediaPlayer /
QMediaRecorder 这类「解码/编码媒体文件」能力才需要的。精简版只用
QCamera + QMediaCaptureSession + QVideoSink 取帧，自己用 QImage 编 JPEG、
手写 MJPEG AVI，完全不碰 FFmpeg。

本脚本改成「从导入表递归求闭包」：
  1. 根 = exe + 显式保留的 Qt 插件（平台/样式/摄像头后端/语音/JPEG 图片格式）
  2. 对每个 PE 用 objdump -p 读导入表，凡能在 Qt/MSYS2 的 bin 目录里找到的
     就复制，找不到的视为系统 DLL（kernel32、d3d11 等）跳过
  3. 输出清单与体积，便于对比

摄像头后端选择：Qt 6 在 Windows 上默认用 ffmpeg 后端，但它同时提供
windowsmediaplugin（WMF）。两者都实现了 QCamera/QImageCapture/QVideoSink，
只保留 WMF 后 Qt 会自动回退（实测 `Available backends QList("windows")`），
于是整棵 FFmpeg 树都可以去掉。

用法：
    python tools/deploy_lite.py --exe build_rel/RadarSystemLite.exe \\
        --qt-bin C:/msys64/ucrt64/bin --out package/RadarSystemLite-win64
"""

import argparse
import os
import shutil
import subprocess
import sys
from pathlib import Path

# 运行时真正需要的插件。删掉任何一个都会丢功能，加一个就多一份体积：
#   platforms/qwindows            窗口系统（没有它程序起不来）
#   styles/qmodernwindowsstyle    Win10/11 原生控件样式
#   texttospeech/qtexttospeech_sapi 采集开始/结束播报
#   imageformats/qjpeg            QImage 编解码 JPEG（录 AVI、存截图都要）
#   imageformats/qico             窗口/任务栏图标
# 摄像头后端按 --media-backend 追加（见 MEDIA_PLUGINS）：
#   wmf    只留 Windows 原生 WMF 后端（默认，最省体积，不需要 FFmpeg）
#   ffmpeg 只留 FFmpeg 后端（会连带整棵编解码器树，约 +139 MB）
#   both   两个都留（Qt 优先 ffmpeg，删掉它自动回退 WMF）
KEEP_PLUGINS = [
    "platforms/qwindows.dll",
    "styles/qmodernwindowsstyle.dll",
    "texttospeech/qtexttospeech_sapi.dll",
    "imageformats/qjpeg.dll",
    "imageformats/qico.dll",
]

WMF_PLUGIN = "multimedia/windowsmediaplugin.dll"
FFMPEG_PLUGIN = "multimedia/ffmpegmediaplugin.dll"

MEDIA_PLUGINS = {
    "wmf": [WMF_PLUGIN],
    "ffmpeg": [FFMPEG_PLUGIN],
    "both": [WMF_PLUGIN, FFMPEG_PLUGIN],
}

# 随包分发的数据文件：(仓库内路径, 包内文件名)
# commond_official.txt 才是「一键雷达配置」真正读的那份（官方上位机日志逐帧
# 提取，65 行含 #delay 时序标注）；commond/commond.txt 是 43 条的精简清单，
# 程序不读它，别搞混。
DATA_FILES = [
    ("commond/commond_official.txt", "commond_official.txt"),
    ("docs/使用说明-Lite.txt", "使用说明.txt"),
]


def pe_imports(path):
    """返回 PE 文件的导入 DLL 名列表（objdump -p）。"""
    try:
        out = subprocess.run(
            ["objdump", "-p", str(path)],
            capture_output=True, text=True, check=False,
        ).stdout
    except OSError:
        return []
    names = []
    for line in out.splitlines():
        marker = "DLL Name: "
        if marker in line:
            names.append(line.split(marker, 1)[1].strip())
    return names


def resolve(name, search_dirs):
    """在搜索目录里找 DLL，找不到返回 None（= 系统 DLL）。"""
    low = name.lower()
    for d in search_dirs:
        for cand in (d / name, d / low):
            if cand.is_file():
                return cand
    return None


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--exe", required=True, help="RadarSystemLite.exe 路径")
    ap.add_argument("--qt-bin", required=True, help="Qt/MSYS2 的 bin 目录（含 Qt6*.dll）")
    ap.add_argument("--out", required=True, help="输出目录")
    ap.add_argument("--repo", default=".", help="仓库根目录（取数据文件）")
    ap.add_argument("--extra-bin", action="append", default=[],
                    help="额外的 DLL 搜索目录，可多次指定")
    ap.add_argument("--media-backend", choices=sorted(MEDIA_PLUGINS), default="wmf",
                    help="摄像头后端：wmf（默认，最省体积）/ ffmpeg（带整棵编解码器树）/ both")
    args = ap.parse_args()

    exe = Path(args.exe)
    if not exe.is_file():
        sys.exit("找不到 exe: %s" % exe)

    repo = Path(args.repo)
    out = Path(args.out)

    search_dirs = [Path(p) for p in [args.qt_bin] + args.extra_bin]
    # 插件从 Qt 安装目录的 plugins/ 下取
    qt_plugin_root = Path(args.qt_bin).parent / "share" / "qt6" / "plugins"
    if not qt_plugin_root.is_dir():
        qt_plugin_root = Path(args.qt_bin).parent / "plugins"

    # ---- 清空输出目录（旧包里的残留一律不保留） ----
    if out.exists():
        for item in out.iterdir():
            if item.is_dir():
                shutil.rmtree(item)
            else:
                item.unlink()
    out.mkdir(parents=True, exist_ok=True)

    # ---- 复制 exe 与插件 ----
    shutil.copy2(exe, out / exe.name)
    roots = [out / exe.name]
    plugin_copied = []
    plugins = list(KEEP_PLUGINS) + MEDIA_PLUGINS[args.media_backend]
    for rel in plugins:
        src = qt_plugin_root / rel
        if not src.is_file():
            sys.exit("缺少插件: %s" % src)
        dst = out / rel
        dst.parent.mkdir(parents=True, exist_ok=True)
        shutil.copy2(src, dst)
        roots.append(dst)
        plugin_copied.append(rel)

    # ---- 导入表闭包 ----
    copied = {}
    queue = list(roots)
    seen = set()
    while queue:
        cur = queue.pop()
        key = str(cur).lower()
        if key in seen:
            continue
        seen.add(key)
        for dep in pe_imports(cur):
            src = resolve(dep, search_dirs)
            if src is None:
                continue  # 系统 DLL
            dst = out / src.name
            if not dst.exists():
                shutil.copy2(src, dst)
            copied[src.name.lower()] = src.name
            if dst not in queue:
                queue.append(dst)

    # ---- 数据文件 ----
    data_copied = []
    for rel, name in DATA_FILES:
        src = repo / rel
        if src.is_file():
            shutil.copy2(src, out / name)
            data_copied.append(name)
        else:
            print("  [警告] 缺少数据文件: %s" % rel)

    # ---- 报告 ----
    def size_of(files):
        return sum((out / f).stat().st_size for f in files) / 1048576.0

    dlls = sorted(p.name for p in out.glob("*.dll"))
    total = sum(p.stat().st_size for p in out.rglob("*") if p.is_file()) / 1048576.0
    print("发布包: %s" % out)
    print("  DLL %d 个（其中拷贝自依赖解析 %d 个）" % (len(dlls), len(copied)))
    print("  摄像头后端: %s" % args.media_backend)
    print("  插件 %d 个: %s" % (len(plugin_copied), ", ".join(plugin_copied)))
    print("  数据 %d 个: %s" % (len(data_copied), ", ".join(data_copied)))
    print("  合计 %.1f MB" % total)
    biggest = sorted(dlls, key=lambda f: -(out / f).stat().st_size)[:8]
    print("  最大的几个: " + ", ".join(
        "%s %.1fMB" % (f, (out / f).stat().st_size / 1048576.0) for f in biggest))


if __name__ == "__main__":
    main()
