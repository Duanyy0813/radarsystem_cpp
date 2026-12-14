#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""生成 RadarSystemLite 的最小发布包（只带真正会被加载的文件，并按用途分类摆放）。

### 为什么不用 windeployqt

windeployqt 按「Qt 模块」拷贝依赖，会把整个 FFmpeg 编解码器树（x265/aom/
rav1e/SVT-AV1/x264/jxl/rsvg/gnutls/icu…）一起带进来 —— 那是 QMediaPlayer /
QMediaRecorder 这类「解码/编码媒体文件」能力才需要的。精简版只用
QCamera + QMediaCaptureSession + QVideoSink 取帧，自己用 QImage 编 JPEG、
手写 MJPEG AVI，完全不碰 FFmpeg。

所以改成「从导入表递归求闭包」：
  1. 根 = 主程序 exe + 启动器 + 显式保留的 Qt 插件（平台/样式/摄像头后端/语音/JPEG）
  2. 对每个 PE 用 objdump -p 读导入表，凡能在 Qt/MSYS2 的 bin 目录里找到的
     就复制，找不到的视为系统 DLL（kernel32、d3d11 等）跳过
  3. 输出清单与体积，便于对比

### 目录布局与它的硬约束

Windows 的加载器只会从「exe 所在目录 → 系统目录 → 当前目录 → PATH」找静态
导入的 DLL，子目录不会自动被搜索；MinGW 又不支持 delay-load，没法让主程序
自己在 main 之后补解析依赖。所以分类摆放必须配合一个启动器：

    包根/
      RadarSystemLite.exe      启动器（tools/launcher）：把 bin/ 与 libs/* 注入
                               PATH、设好工作目录与 RADAR_APP_ROOT，再拉起主程序
      使用说明.txt
      commond_official.txt     一键配置读的官方序列（含 #delay 时序标注）
      iwr6843_config.txt       IWR6843 那条链路的配置（31 条 mmwDemo CLI 命令）
      bin/                     主程序 + Qt6 模块 + qt.conf
      libs/<类别>/              第三方与工具链 DLL（启动器运行时枚举，不写死）
      plugins/<类别>/           Qt 插件

新增一个 libs 子目录不需要改启动器 —— 它会枚举 libs/ 下所有目录挂到 PATH。

### 摄像头后端

Qt 6 在 Windows 上默认用 ffmpeg 后端，但它同时提供 windowsmediaplugin（WMF）。
两者都实现了 QCamera/QImageCapture/QVideoSink，只保留 WMF 后 Qt 会自动回退
（实测 `Available backends QList("windows")`），于是整棵 FFmpeg 树都可以去掉。
个别相机驱动在 WMF 下异常时用 --media-backend ffmpeg 或 both。

用法：
    python tools/deploy_lite.py \\
        --exe build_lite/RadarSystemLiteCore.exe \\
        --launcher build_lite/Launcher.exe \\
        --qt-bin C:/msys64/ucrt64/bin \\
        --out package/RadarSystemLite-win64
"""

import argparse
import os
import shutil
import subprocess
import sys
from pathlib import Path

# ---------------------------------------------------------------------------
# 运行时真正需要的插件。删掉任何一个都会丢功能，加一个就多一份体积：
#   platforms/qwindows              窗口系统（没有它程序起不来）
#   styles/qmodernwindowsstyle      Win10/11 原生控件样式
#   texttospeech/qtexttospeech_sapi 采集开始/结束播报
#   imageformats/qjpeg              QImage 编解码 JPEG（录 AVI、存截图都要）
#   imageformats/qico               窗口/任务栏图标
# 摄像头后端按 --media-backend 追加（见 MEDIA_PLUGINS）。
# ---------------------------------------------------------------------------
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

# ---------------------------------------------------------------------------
# DLL 分类。键 = 相对包根的目录，值 = (说明, 匹配函数)。
# 目录名同时是 PATH 里的一个条目，启动器会枚举 libs/ 下所有子目录，所以这里
# 增删分类不需要改启动器代码。顺序有意义：先匹配先生效。
# ---------------------------------------------------------------------------
def _starts(*prefixes):
    lowered = tuple(p.lower() for p in prefixes)
    return lambda name: name.lower().startswith(lowered)


LIB_GROUPS = [
    ("bin", "Qt 模块（主程序直接链接）", _starts("qt6")),
    ("libs/icu", "ICU：Unicode 与本地化数据（单个最大的依赖）", _starts("libicu")),
    ("libs/fftw", "FFTW3：RD 谱的 FFT", _starts("libfftw")),
    ("libs/text", "文字与字体渲染：glib / harfbuzz / freetype / graphite2 / pcre2 / intl / iconv",
     _starts("libglib", "libintl", "libiconv", "libpcre2", "libharfbuzz",
             "libfreetype", "libgraphite2")),
    ("libs/image", "图像编解码与压缩：jpeg / png / zlib / zstd / brotli / bz2",
     _starts("libjpeg", "libpng", "zlib", "libzstd", "libbrotli", "libbz2", "libb2-",
             "libtiff", "libwebp")),
    ("libs/core", "C/C++ 运行时与基础工具：gcc / stdc++ / winpthread / double-conversion / md4c",
     _starts("libgcc", "libstdc++", "libwinpthread", "libdouble-conversion", "libmd4c")),
    ("libs/core", "其余第三方库（兜底）", lambda name: True),
]

# 分类目录都必须在启动器的 PATH 覆盖范围内：bin/ 与 libs/<任意一层>
assert all(g[0] == "bin" or g[0].startswith("libs/") for g in LIB_GROUPS)

# 只有 FFmpeg 后端才会带来的一堆编解码器，单独一类，免得混进 libs/core
FFMPEG_HINTS = ("avcodec", "avformat", "avutil", "swscale", "swresample",
                "avfilter", "avdevice", "x265", "x264", "aom", "rav1e", "svt-av1",
                "jxl", "rsvg", "cairo", "pango", "gnutls", "hogweed", "nettle",
                "unistring", "tasn1", "p11-kit", "idn2", "gmp", "mp3lame",
                "opus", "vorbis", "vpx", "webp", "dav1d", "zimg", "placebo",
                "ass", "fontconfig", "expat", "fribidi", "datrie", "thai",
                "graphite2", "lzo", "snappy", "srt", "ssh", "xml2")

# 随包分发的数据文件：(仓库内路径, 包内相对路径)
# commond_official.txt 是「一键配置」真正读的那份（官方上位机日志逐帧提取，
# 含 #delay 时序标注）；commond/commond.txt 是 43 条的精简清单，
# 程序不读它，别搞混。
DATA_FILES = [
    ("commond/commond_official.txt", "config/commond_official.txt"),
    # IWR6843 那条链路的 mmwDemo CLI 配置，程序按
    # 包根/config/ → 包根/ → exe 目录 的顺序找
    ("config/iwr6843_config.txt", "config/iwr6843_config.txt"),
    # 采集标签：每行一个，界面下拉框读取。用户现场可以直接改这个文件，
    # 不需要重新打包；程序只在文件不存在时自动生成模板。
    ("config/labels.txt", "config/labels.txt"),
    ("docs/使用说明-Lite.txt", "使用说明.txt"),
    # 骨骼工具（估计 + 3D 查看）：只处理已采集目录，不需要相机在线；
    # 依赖见同目录 requirements-pose3d.txt（Python 3.10~3.12，mediapipe 0.10.x）
    ("tools/pose/pose3d_offline.py", "tools/pose/pose3d_offline.py"),
    ("tools/pose/pose3d_view.py", "tools/pose/pose3d_view.py"),
    ("tools/pose/requirements-pose3d.txt", "tools/pose/requirements-pose3d.txt"),
    # DCA1000 UDP 应答探针（只依赖 Python 标准库），用于区分 TI 无数据是
    # 程序问题还是 PC<->DCA 网络/防火墙问题
    ("tools/dca_ping.py", "tools/dca_ping.py"),
]

# 运行期动态加载、导入表扫描看不到的库；缺了对应功能直接不可用。
# realsense2.dll / GuideUSB2LiveStream.dll 都是 LoadLibrary 加载，
# libusb0.dll 是红外 SDK 的同目录依赖，三个必须一起进 bin/。
RUNTIME_LIBS = [
    "bin/realsense2.dll",
    "bin/GuideUSB2LiveStream.dll",
    "bin/libusb0.dll",
]

# Windows 自带、不需要随包分发的系统 DLL（导入表闭包校验用）。
SYSTEM_DLLS = {
    "kernel32.dll", "user32.dll", "gdi32.dll", "advapi32.dll", "shell32.dll",
    "shlwapi.dll", "ole32.dll", "oleaut32.dll", "imm32.dll", "shcore.dll",
    "winmm.dll", "wtsapi32.dll", "comdlg32.dll", "d3d9.dll", "d3d12.dll",
    "dxgi.dll", "dwmapi.dll", "evr.dll", "mf.dll", "mfplat.dll",
    "mfreadwrite.dll", "propsys.dll", "dxva2.dll", "uxtheme.dll",
    "setupapi.dll", "ws2_32.dll", "iphlpapi.dll", "dbghelp.dll", "version.dll",
    "crypt32.dll", "bcrypt.dll", "ncrypt.dll", "secur32.dll", "wldap32.dll",
    "psapi.dll", "powrprof.dll", "userenv.dll", "netapi32.dll",
    "normaliz.dll", "dwrite.dll", "d2d1.dll", "opengl32.dll", "glu32.dll",
    "msvcrt.dll", "winhttp.dll", "wininet.dll", "rpcrt4.dll", "hid.dll",
    "cfgmgr32.dll", "authz.dll", "avrt.dll", "dnsapi.dll", "mpr.dll",
    "mswsock.dll", "usp10.dll", "winusb.dll", "ntdll.dll", "combase.dll",
    "oleacc.dll", "uiautomationcore.dll", "d3d11.dll", "d3d10.dll",
    "d3d10_1.dll", "d3d9on12.dll", "vulkan-1.dll", "dcomp.dll",
    "windowscodecs.dll", "msimg32.dll", "wtsapi32.dll",
}


def verify_package(out, media_backend):
    """发布包完整性自检：必需文件 + Qt 插件 + 全部 PE 的导入表闭包。

    任何非系统 DLL 缺失、必需插件缺失都视为失败 —— 现场只会表现为
    "双击没反应/某个功能静默不可用"，必须在打包时就拦住。
    """
    problems = []
    for rel in ["RadarSystemLite.exe", "使用说明.txt",
                "config/commond_official.txt", "config/iwr6843_config.txt",
                "config/labels.txt",
                "tools/DcaNetworkSetup.exe",
                "tools/pose/pose3d_offline.py", "tools/pose/pose3d_view.py",
                "tools/pose/requirements-pose3d.txt",
                "tools/dca_ping.py",
                "tools/红外驱动/安装红外驱动.bat", "tools/红外驱动/libusb0.sys",
                "bin/RadarSystemLiteCore.exe", "bin/qt.conf"]:
        if not (out / rel).is_file():
            problems.append("缺少 %s" % rel)
    for rel in RUNTIME_LIBS:
        if not (out / rel).is_file():
            problems.append("缺少 %s（运行时 LoadLibrary 加载，导入表扫描看不到）" % rel)
    for rel in list(KEEP_PLUGINS) + MEDIA_PLUGINS[media_backend]:
        if not (out / "plugins" / rel).is_file():
            problems.append("缺少插件 plugins/%s" % rel)

    pes = [p for p in out.rglob("*")
           if p.is_file() and p.suffix.lower() in (".exe", ".dll")]
    present = {p.name.lower() for p in pes}
    missing = {}
    for p in pes:
        for dep in pe_imports(p):
            low = dep.lower()
            if low in SYSTEM_DLLS or low.startswith("api-ms-win-"):
                continue
            if low not in present:
                missing.setdefault(dep, set()).add(str(p.relative_to(out)))

    for dep, users in sorted(missing.items()):
        problems.append("缺少 %s（被 %s 引用）" % (dep, ", ".join(sorted(users)[:3])))
    if problems:
        print("  [完整性检查] FAIL")
        for msg in problems:
            print("    - " + msg)
        return False
    print("  [完整性检查] PASS：%d 个 PE 文件，导入表闭包与必需的运行时库/插件齐全"
          % len(pes))
    return True


# qt.conf 放在 bin/（主程序同目录）。Qt 以 exe 所在目录为基准解析这里的相对
# 路径，所以 ../plugins 指回包根的 plugins/。没有它 Qt 会去 Qt 安装目录或
# exe 目录下找插件，两种都不存在于发布包。
QT_CONF = """[Paths]
Plugins = ../plugins
"""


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


def classify(dll_name, media_backend):
    """按用途给 DLL 选目录。返回 (相对包根的目录, 是否落到兜底规则)。

    兜底会被单独标出来 —— 依赖换了版本多出一个新 DLL 时，能立刻看到
    "这个还没归类"，而不是悄悄混进 libs/core。
    """
    low = dll_name.lower()
    if media_backend != "wmf" and "ffmpeg" not in low:
        # 只有带了 FFmpeg 后端时才可能真出现这一批
        if any(h in low for h in FFMPEG_HINTS):
            return "libs/ffmpeg", False
    for rel, _desc, match in LIB_GROUPS[:-1]:   # 最后一条是兜底，单独处理
        if match(dll_name):
            return rel, False
    return "libs/core", True


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--exe", required=True, help="主程序 RadarSystemLiteCore.exe 路径")
    # 必需而不是可选：没有启动器就只能把 DLL 全平铺在根目录，那是已经被替换掉的
    # 旧布局。若允许"不带启动器也生成分类包"，产出的包一定起不来，所以直接拒绝。
    ap.add_argument("--launcher", required=True,
                    help="启动器 Launcher.exe 路径（复制为根目录的 RadarSystemLite.exe）")
    ap.add_argument("--qt-bin", required=True, help="Qt/MSYS2 的 bin 目录（含 Qt6*.dll）")
    ap.add_argument("--out", required=True, help="输出目录")
    ap.add_argument("--repo", default=".", help="仓库根目录（取数据文件）")
    ap.add_argument("--extra-bin", action="append", default=[],
                    help="额外的 DLL 搜索目录，可多次指定")
    ap.add_argument("--media-backend", choices=sorted(MEDIA_PLUGINS), default="wmf",
                    help="摄像头后端：wmf（默认，最省体积）/ ffmpeg（带整棵编解码器树）/ both")
    ap.add_argument("--realsense-dll", default=None,
                    help="realsense2.dll 路径；不传则自动探测 SDK 安装目录。"
                         "它是运行时 LoadLibrary 加载的，不出现在导入表里，"
                         "所以必须由本脚本显式复制；找不到就跳过（程序运行时仍会自行搜索）")
    ap.add_argument("--infrared-dir", default=None,
                    help="红外 SDK 目录（含 GuideUSB2LiveStream.dll 与 libusb0.dll）；"
                         "不传则自动探测常见位置。两个 DLL 必须一起放到 bin/，"
                         "因为 SDK 运行时 LoadLibrary 加载且依赖 libusb0.dll")
    ap.add_argument("--netsetup", default=None,
                    help="DCA1000 网口配置工具 exe；不传则在 exe 同目录/仓库 build_lite "
                         "下自动查找 DcaNetworkSetup.exe（缺失即失败）")
    args = ap.parse_args()

    exe = Path(args.exe)
    if not exe.is_file():
        sys.exit("找不到主程序: %s" % exe)

    launcher = Path(args.launcher)
    if not launcher.is_file():
        sys.exit("找不到启动器: %s" % launcher)

    repo = Path(args.repo)
    out = Path(args.out)

    search_dirs = [Path(p) for p in [args.qt_bin] + args.extra_bin]
    # 插件从 Qt 安装目录的 plugins/ 下取
    qt_plugin_root = Path(args.qt_bin).parent / "share" / "qt6" / "plugins"
    if not qt_plugin_root.is_dir():
        qt_plugin_root = Path(args.qt_bin).parent / "plugins"

    # ---- 清空输出目录（旧包里的残留一律不保留） ----
    # 但 captures/ 和 logs/ 是用户在发布包里攒下的采集数据与运行日志，
    # 刷新程序时必须原地保留，绝不能被打包脚本删掉。
    keep_dirs = {"captures", "logs"}
    if out.exists():
        for item in out.iterdir():
            if item.is_dir():
                if item.name in keep_dirs:
                    continue
                shutil.rmtree(item)
            else:
                item.unlink()
    out.mkdir(parents=True, exist_ok=True)

    # ---- 启动器（根目录，用户双击/命令行调用的入口） ----
    root_exe_name = "RadarSystemLite.exe"
    shutil.copy2(launcher, out / root_exe_name)

    # ---- DCA 网口配置工具（独立 exe，和主程序权限解耦） ----
    # IWR6843 换电脑后必须把千兆网口配成 192.168.33.x，这个工具是现场必需品，
    # 不能像以前那样"给了才拷"。
    netsetup = Path(args.netsetup) if args.netsetup else None
    if netsetup is None:
        for cand in (exe.parent / "DcaNetworkSetup.exe",
                     repo / "build_lite" / "DcaNetworkSetup.exe"):
            if cand.is_file():
                netsetup = cand
                break
    if netsetup is None or not netsetup.is_file():
        sys.exit("找不到 DcaNetworkSetup.exe：请先构建 DcaNetworkSetup 目标，"
                 "或用 --netsetup 指定路径")
    (out / "tools").mkdir(parents=True, exist_ok=True)
    shutil.copy2(netsetup, out / "tools" / "DcaNetworkSetup.exe")
    print("  DCA 网口配置工具: tools/DcaNetworkSetup.exe（%s）" % netsetup)

    # ---- 主程序进 bin/ ----
    bin_dir = out / "bin"
    bin_dir.mkdir(parents=True, exist_ok=True)
    shutil.copy2(exe, bin_dir / exe.name)
    (bin_dir / "qt.conf").write_text(QT_CONF, encoding="utf-8")

    # ---- RealSense DLL ----
    # 主程序用 LoadLibrary 动态加载它，导入表里看不到，闭包扫描不会带上。
    # 放在 bin/（exe 同目录）时，RealSenseApi::findLibrary 第一个候选就命中。
    rs_src = None
    if args.realsense_dll:
        rs_src = Path(args.realsense_dll)
        if not rs_src.is_file():
            sys.exit("找不到指定的 realsense2.dll: %s" % rs_src)
    else:
        import os
        profile = os.environ.get("USERPROFILE", "")
        candidates = []
        if profile:
            candidates.append(Path(profile) / "Documents" / "RealSense SDK 2.0"
                              / "bin" / "x64" / "realsense2.dll")
        candidates += [Path("C:/Program Files/Intel RealSense SDK 2.0/bin/x64/realsense2.dll"),
                       Path("C:/Program Files (x86)/Intel RealSense SDK 2.0/bin/x64/realsense2.dll")]
        for c in candidates:
            if c.is_file():
                rs_src = c
                break
    if rs_src:
        shutil.copy2(rs_src, bin_dir / "realsense2.dll")
        print("  RealSense DLL: %s (%.1f MB)" % (rs_src, rs_src.stat().st_size / 1048576.0))
    else:
        print("  RealSense DLL: 未找到，跳过（程序运行时仍会搜索 SDK 目录）")

    # ---- 红外热像 SDK DLL（GuideUSB2LiveStream.dll + libusb0.dll）----
    # 同样是运行时 LoadLibrary，导入表扫描拿不到；SDK 依赖同目录的 libusb0.dll，
    # 两个必须一起放 bin/。探测顺序：显式目录 -> 环境变量 -> 常见安装位置。
    import os as _os
    ir_dirs = []
    if args.infrared_dir:
        ir_dirs.append(Path(args.infrared_dir))
    if _os.environ.get("RADAR_IR_DLL"):
        ir_dirs.append(Path(_os.environ["RADAR_IR_DLL"]).parent)
    ir_dirs += [
        Path("E:/IRC_HPE_System-v2/IRC_HPE_System-v2/IRC"),
        Path("C:/Program Files/GUIDE/IRC/IRC"),
    ]
    ir_copied = False
    for d in ir_dirs:
        sdk = d / "GuideUSB2LiveStream.dll"
        libusb = d / "libusb0.dll"
        if sdk.is_file():
            shutil.copy2(sdk, bin_dir / "GuideUSB2LiveStream.dll")
            if libusb.is_file():
                shutil.copy2(libusb, bin_dir / "libusb0.dll")
                print("  红外 SDK: %s + libusb0.dll" % sdk)
            else:
                print("  红外 SDK: %s（同目录未找到 libusb0.dll，请确认驱动已装）" % sdk)
            ir_copied = True
            break
    if not ir_copied:
        print("  红外 SDK: 未找到 GuideUSB2LiveStream.dll，跳过"
              "（程序运行时仍会按 RADAR_IR_DLL / 程序目录搜索）")

    # ---- 红外重复开关诊断探针 ----
    # 现场若「开->关->再开」失败，可在 bin/ 里运行它拿到每轮 openstream 返回码
    # 与帧数，用于区分 SDK 会话问题和设备/驱动问题。
    ir_probe = repo / "tools" / "ir_probe_reopen.exe"
    if ir_probe.is_file():
        shutil.copy2(ir_probe, bin_dir / "ir_probe_reopen.exe")
        print("  红外重开探针: bin/ir_probe_reopen.exe")

    roots = [bin_dir / exe.name, out / root_exe_name]

    # ---- 插件进 plugins/ ----
    plugin_copied = []
    plugins = list(KEEP_PLUGINS) + MEDIA_PLUGINS[args.media_backend]
    for rel in plugins:
        src = qt_plugin_root / rel
        if not src.is_file():
            sys.exit("缺少插件: %s" % src)
        dst = out / "plugins" / rel
        dst.parent.mkdir(parents=True, exist_ok=True)
        shutil.copy2(src, dst)
        roots.append(dst)
        plugin_copied.append(rel)

    # ---- 导入表闭包，边解析边按类归档 ----
    placed = {}   # dll 名小写 -> (相对包根目录, 文件名, 是否兜底)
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
            low = src.name.lower()
            if low in placed:
                continue
            rel_dir, fallback = classify(src.name, args.media_backend)
            dst = out / rel_dir / src.name
            dst.parent.mkdir(parents=True, exist_ok=True)
            shutil.copy2(src, dst)
            placed[low] = (rel_dir, src.name, fallback)
            queue.append(dst)

    # ---- 自检：每个复制的 DLL 都必须落在启动器会挂到 PATH 的目录里 ----
    bad = [name for rel_dir, name, _f in placed.values()
           if not (rel_dir == "bin" or rel_dir.startswith("libs/"))]
    if bad:
        sys.exit("以下 DLL 不在启动器的搜索目录内，程序会起不来：%s" % bad)

    # ---- 数据文件（使用说明 + 程序必需的两份配置；验证报告不进发布包） ----
    data_copied = []
    all_data = list(DATA_FILES)
    for rel, name in all_data:
        src = repo / rel
        if src.is_file():
            dst = out / name
            dst.parent.mkdir(parents=True, exist_ok=True)
            shutil.copy2(src, dst)
            data_copied.append(name)
        else:
            print("  [警告] 缺少数据文件: %s" % rel)

    # ---- 红外热像驱动 + 一键安装脚本 ----
    # 摄像头内核驱动 libusb0.sys 每台新电脑要装一次（绿色程序本身不装驱动）。
    # 放 tools/红外驱动/，与 DCA 网口工具一起归到 tools/ 下。
    ir_src = repo / "tools" / "ir_driver"
    ir_dst_name = "红外驱动"
    ir_copied = []
    if ir_src.is_dir():
        ir_dst = out / "tools" / ir_dst_name
        ir_dst.mkdir(parents=True, exist_ok=True)
        for f in sorted(ir_src.iterdir()):
            if f.is_file():
                shutil.copy2(f, ir_dst / f.name)
                ir_copied.append(f.name)
        print("  红外驱动 %d 个: tools/%s/" % (len(ir_copied), ir_dst_name))
    else:
        print("  [警告] 缺少红外驱动目录: %s" % ir_src)

    # ---- 报告 ----
    total = sum(p.stat().st_size for p in out.rglob("*") if p.is_file()) / 1048576.0
    root_files = sorted(p.name for p in out.iterdir() if p.is_file())
    root_dirs = sorted(p.name for p in out.iterdir() if p.is_dir())
    print("发布包: %s" % out)
    print("  根目录: %s | %s/" % (", ".join(root_files), ", ".join(root_dirs)))
    print("  摄像头后端: %s" % args.media_backend)
    print("  插件 %d 个" % len(plugin_copied))
    print("  数据 %d 个: %s" % (len(data_copied), ", ".join(data_copied)))
    print("  合计 %d 个 DLL / %.1f MB" % (len(placed), total))
    print()
    by_dir = {}
    fallback = {}
    for rel_dir, name, is_fallback in placed.values():
        by_dir.setdefault(rel_dir, []).append(name)
        if is_fallback:
            fallback.setdefault(rel_dir, []).append(name)
    for d in sorted(by_dir):
        files = sorted(by_dir[d])
        size = sum((out / d / f).stat().st_size for f in files) / 1048576.0
        desc = next((g[1] for g in LIB_GROUPS if g[0] == d), "")
        print("  %-14s %2d 个  %6.1f MB  %s" % (d + "/", len(files), size, desc))
        print("                 %s" % ", ".join(files))
        if fallback.get(d):
            print("                 [未分类，落兜底] %s" % ", ".join(sorted(fallback[d])))

    # ---- 完整性检查：缺库/缺插件直接失败，不产出"看起来正常"的包 ----
    print()
    if not verify_package(out, args.media_backend):
        sys.exit("发布包完整性检查失败，请按上面的缺项补齐后重新打包")


if __name__ == "__main__":
    main()
