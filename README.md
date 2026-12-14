# RadarSystem Lite — 六路传感器同步采集与回放

本仓库当前开发分支为 `lite`，交付物是 **RadarSystemLite**：一个 Qt6/C++ 桌面程序，
在同一时间轴下同步采集、落盘、回放六路传感器数据，供毫米波雷达 + 视觉的研究与数据采集使用。

最新发布：**v0.3.0**（2026-12-14），下载 `RadarSystemLite-0.3.0-win64.zip`：
[GitHub Release](https://github.com/Duanyy0813/radarsystem_cpp/releases/tag/v0.3.0)。

| 通道 | 传感器 | 接口 | 采集产物 |
| --- | --- | --- | --- |
| ① RGB 视频 | RealSense（或普通 UVC 相机） | USB 3.0 | `video.avi`（MJPEG，原始分辨率） |
| ② 深度 | RealSense Z16 | USB 3.0 | `depth.raw`（uint16 LE，行主序） |
| ③ 红外热像 | GUIDE mini212 / Mars | USB 2.0 | `infrared.raw`（256×192 int16） |
| ④ 华为毫米波 RD 谱 | 华为雷达（ICLH/ICLT 协议） | 串口 256000 | `huawei.dat`（只含完整帧） |
| ⑤ TI RD 谱 | IWR6843 + DCA1000EVM | 千兆网 UDP | `ti.bin`（393216 B/帧，无文件头） |
| ⑥ 点云 | SkyRely SKY32B750 | CP210x 串口 2 Mbps | `skyrely.dat`（SKYR 记录） |

界面左侧是可滚动的全部控制，右侧是 3×2 六路预览；每一路都有独立的连接/开始开关，
互不依赖。现场操作步骤见 [docs/使用说明-Lite.txt](docs/使用说明-Lite.txt)。

## 界面演示

[![RadarSystem Lite 采集界面](docs/assets/capture-ui.gif)](docs/assets/capture-ui.mp4)

点击动图查看完整视频：[docs/assets/capture-ui.mp4](docs/assets/capture-ui.mp4)。

## 构建

MSYS2 UCRT64 shell：

```bash
pacman -S --needed mingw-w64-ucrt-x86_64-toolchain mingw-w64-ucrt-x86_64-cmake \
  mingw-w64-ucrt-x86_64-qt6-base mingw-w64-ucrt-x86_64-qt6-serialport \
  mingw-w64-ucrt-x86_64-qt6-multimedia mingw-w64-ucrt-x86_64-qt6-multimedia-wmf \
  mingw-w64-ucrt-x86_64-qt6-speech
cmake -S . -B build_lite -G Ninja
cmake --build build_lite --target RadarSystemLite RadarSystemLauncher
```

`RadarSystem` 是完整版目标（含 CFAR/DOA/3D 点云/TCP 发布，对应 `master` 分支）；
`lite` 分支的交付目标是 `RadarSystemLite`，输出 `build_lite/RadarSystemLiteCore.exe`，
发布时由启动器 `Launcher.exe` 改名放在包根目录。

依赖：Qt6 Widgets / SerialPort / Network / Multimedia / TextToSpeech、FFTW3；
RealSense SDK 与红外 SDK 都是运行时 `LoadLibrary` 动态加载，不参与链接。

## 采集产物与对齐

一次采集写入 `captures/capture_<时间戳>/`，目录里只有数据文件与 `sync.csv`：

```
video.avi      ① MJPEG，帧率 = 基准模态帧率（抽稀后）
depth.raw      ② uint16 小端、行主序；米 = 像素值 × depthScale（见 camera_info.json）
infrared.raw   ③ 每帧 98304 B（256×192 int16）
huawei.dat     ④ 华为雷达整帧字节（只含完整帧）
ti.bin         ⑤ 每帧 393216 B，无文件头
skyrely.dat    ⑥ 'SKYR' + 帧长 + RangeRes + VelRes + 设备帧
sync.csv       18 列对齐表（见下；末列 label = 本次采集标签）
camera_info.json  RealSense 采集时自动生成
```

`sync.csv` 每行 = 一个对齐单元（锚的一帧，一帧不漏）：

```
pairIdx,refModality,tsMs,offsetMs,
videoTsMs,videoErrMs,depthTsMs,depthErrMs,
huaweiTsMs,huaweiErrMs,tiTsMs,tiErrMs,
infraredTsMs,infraredErrMs,skyTsMs,skyErrMs,maxAbsErrMs,label
```

- 某一路这一组有对齐帧就写时刻，数据文件里就有对应的一帧；留空表示这一组缺这一路，
  数据文件里没有对应帧。取第 k 帧时按「该列非空的行」顺序数，回放与
  `tools/check_capture.py` 都按这个口径。
- 某路已出过帧但连续 2 s 无新帧（红外/点云松动、串口掉线）时，之后的组在该列留空，
  恢复后继续写入；锚自己断流时自动换到仍活着的最慢一路。
- 末列 `label` 是本次采集的数据标签，每行重复同一个值（空标签写空列）。放在行内是
  为了让「按标签筛帧」不用再去别处找；标签里不能带逗号，界面加载时会自动换成下划线。
- 文件是 **UTF-8 带 BOM**：Excel / WPS 双击打开时按本地代码页（GBK）解释中文，
  没有 BOM 会把 `站立` 显示成 `绔欑珛`。读取端（Qt 回放、`tools/` 各脚本）都已按
  带 BOM 处理；自己写脚本请用 `utf-8-sig`（Python）读。加 BOM 之前采的旧目录没有它，
  内容仍是正确的 UTF-8，只是 Excel 里中文会花。

### 对齐规则（`src/SessionAlign.*`）

对齐引擎按各路实际帧周期选「最慢的一路」作锚，组时刻取锚帧的到达时刻，
其余通道在锚时刻附近做最近邻配对（等待窗口 150 ms，迟到的帧进入下一组）。

为了避免起采瞬间更快的红外/点云抢先当锚、把组间的雷达帧裁掉，另加两条规则：

1. **雷达锚优先**：录了雷达时（保存雷达数据或点云），锚固定为华为雷达，从第 0 组
   起生效；雷达真断流（2 s 无帧）或缺席超过 0.5 s 才让位给其他通道，恢复后立即切回。
2. **启动缓冲**：点击开始后先缓冲约 250 ms（六路都出过一帧可提前结束），第 0 组用
   各路时间上最近的帧配对，避免相机解码/雷达组帧的链路延迟让首组缺路。

其余各路缺帧时只在 `sync.csv` 留空对应列，不丢整组。回归测试：

```bash
PATH=/c/msys64/ucrt64/bin:$PATH g++ -std=c++17 -O2 tools/align_anchor_test.cpp \
  src/SessionAlign.cpp -I src $(pkg-config --cflags --libs Qt6Core) -o build_lite/align_anchor_test.exe
./build_lite/align_anchor_test.exe
```

测试模拟六路不同的到达延迟与相机晚启动，校验「首锚=huawei、华为缺组=0、
首组完整、雷达沉默时正常让位」。

### 采集开关

启动时六项保存（视频/深度/雷达数据/TI ADC/红外/点云）默认全不勾选，并与传感器开关
联动：打开相机自动勾「保存视频」（RealSense 同时勾「保存深度」），连接串口勾
「保存雷达数据」，TI 推流勾「保存 TI 雷达 ADC」，打开红外/点云勾对应项；关闭传感器
自动取消。也可以手动改，本次以开始采集时的状态为准。

未打开的模态在本次自动跳过，不拖住其他路。采集期间只对预览限速（RD 约 10 fps、
点云 20~25 fps），原始数据仍全速逐帧落盘。

**数据标签**：`config/labels.txt` 定义可选标签，每行一个，空行和 `#` 开头的行忽略。
界面「数据采集」里的「标签」下拉框在启动时和每次点「开始采集」前重新读取该文件，
所以现场改完标签文件不用重启程序。选中的标签写进本次 `sync.csv` 的 `label` 列
（每行重复，不额外生成文件）；不主动更改时自动沿用上一次采集的标签（`QSettings` 的
`ui/captureLabel`）。标签文件不存在时程序会在包根 `config/` 下生成一份模板。
标签只随对齐表落盘，不影响任何数据文件的格式与回放。

`camera_info.json` 记录彩色/深度内参（fx/fy/ppx/ppy/畸变模型与系数）、深度单位
（`depthScaleMPerUnit`）以及彩色↔深度外参（旋转 + 平移），供离线姿态估计、
深度反投影使用；换相机或改档位需重新采集。

## 回放

左下「回放采集文件夹...」选择任意 `captures/capture_*` 目录即可，无需设备在线。
回放按 `sync.csv` 时间轴同步全部通道，逐路游标取帧；播完自动从头循环，再点一次
按钮停止。回放只读目录，不生成新文件。

## RealSense 档位与标定

相机下拉框的最后一项是 **RealSense（RGB + 深度）**。选中后同时打开 RGB8 与 Z16
两路流，界面多一张伪彩深度图（近蓝远红），产物是 `video.avi` + `depth.raw` +
`camera_info.json`。

- 档位下拉框读取设备实际支持的「分辨率@帧率」（彩色与 Z16 深度取交集），
  默认 `640x480@15`（六路同开推荐）；换相机或换 USB 口后点「刷新」。
- 普通 UVC 相机与 RealSense 是并列的两个源，随时可切。
- USB2 链路自动把双流降到 15 fps（640×480 RGB + 深度合计约 23 MB/s；30 fps
  约 46 MB/s），给雷达串口留带宽；USB3 正常 30 fps。
- 相机尽量直插主板 USB3 口，不要和红外/串口挤在同一个 USB 2.0 HUB 下。

## 华为雷达配置

「一键配置」加载随包分发的 `config/commond_official.txt`（从官方上位机日志逐帧
提取，含 `#delay 125` 时序标注），按 **ACK 锁步** 下发：发一条等一条响应，
超时清空串口接收缓存后重发（最多 3 次），错误码也重试，结束时打印
`成功 N / 失败 M` 汇总。寄存器块写命令在一份序列里重复出现，协议又没有序号，
所以每条发送前都清残留，避免迟到 ACK 错位。

雷达每帧固定为 3072 chirp × 128 采样（`RadarProtocol::kChirpsPerFrame`），
解析器只输出正好凑满 3072 chirp 的完整帧；中途接入的半帧与丢包组直接丢弃，
`huawei.dat` 因此只含完整帧，回放不依赖设备当前配置。

## TI IWR6843 + DCA1000EVM

1. 接 DCA1000 的千兆网口设为 `192.168.33.30 / 255.255.255.0`（`tools/DcaNetworkSetup.exe`，
   自动申请管理员权限）；DCA1000 设备地址 `192.168.33.180`。
2. 选 IWR6843 的 CLI COM 口 →「开始推流」，程序按 `config/iwr6843_config.txt`
   下发 mmwDemo 配置，再通过 UDP 4096 控制、4098 收数据。

常见故障：**「已启动但一直没数据」/「DCA 命令无回应」**。先完全退出程序，再运行
`tools/dca_ping.py`（只用 Python 标准库）：

```bash
python tools/dca_ping.py
```

- 收到 ACK：PC↔DCA 的 UDP 链路正常，问题在程序侧（检查是否还有旧实例占用 4096，
  或把 logs 里的完整 IWR6843 行发给开发）。
- 收不到 ACK：查网口配置、`ping 192.168.33.180`、Windows 防火墙是否放行
  `bin\RadarSystemLiteCore.exe`（专用 + 公用）。**换解压目录后防火墙规则不会自动
  跟随**，这是「昨天能跑今天不行」的常见原因。

DCA1000 必须网线直连千兆网口，不经交换机/扩展坞；关闭网卡节能；采集目录放本机 SSD。

## 红外热像（GUIDE）

新电脑第一次使用：右键 `tools\红外驱动\安装红外驱动.bat` → 以管理员身份运行
（安装 libusb-win32 内核驱动，一次即可）。程序用长驻会话保持设备打开，
同一进程内可反复开关，关闭后重开无需拔插。

## SkyRely 点云（SKY32B750）

Port 选 CP210x（VID_10C4&PID_EA60）→「打开点云」，约 0.9 s 出帧。固件没有 STOP
命令：关闭时发 `AT+RESET` 让设备回到命令模式并停流（约 1.2 s）；提示「未确认停止」
时重开一次或给设备断电。

显示范围固定为前向 0~5 m / 左右 ±5 m / 高度 ±2 m，点按高度着色；左键拖动旋转、
滚轮缩放、双击复位。

## 离线 3D 姿态（可选）

只处理已采集目录，不需要相机在线。需要 Python 3.10~3.12（3.13 无 mediapipe）：

```bash
pip install -r tools\pose\requirements-pose3d.txt          # 首次，需联网
python tools\pose\pose3d_offline.py captures\capture_xxx
python tools\pose\pose3d_view.py captures\capture_xxx      # 交互滑条，←/→ 逐帧
python tools\pose\pose3d_view.py captures\capture_xxx --root          # 骨盆坐标系
python tools\pose\pose3d_view.py captures\capture_xxx --frame 40 --png
python tools\pose\pose3d_view.py captures\capture_xxx --gif out.gif --fps 15
python tools\pose\pose3d_view.py captures\capture_xxx --save-frames out\skel
```

输出在 `<采集目录>\pose3d\`：`pose3d.csv` / `pose3d.json`（33 关节像素坐标、
可见度、相机系米制 XYZ、骨盆相对坐标）、`pose_overlay.avi`、`run_info.json`。

标定来源按顺序回退：`camera_info.json` 中的 `depthToColor` → 反算
`colorToDepth` → 单位外参（旋转=I、平移=0，不补偿约 15 mm 深彩基线）；
整个文件缺失时，640×480 采集按内置 D435i 默认标定继续（会告警，内参有个体差异）。
结尾会打印「深度对齐覆盖」与「关节 3D 率」，覆盖率明显偏低说明标定与该批数据的
档位/内外参不一致，或者主体太远。

## 工具与自测

程序内置的命令行自测（结果同时写入 `logs\`）：

```
--selftest <raw.dat> [秒]            录制文件回放自测
--align-selftest <raw.dat> [秒]      多模态在线对齐自测
--rs-selftest [秒]                   相机 RGB+深度自测（需 RealSense）
--rs-load-selftest <raw.dat> [秒]    相机 + 雷达数据回放共存压测
--rs-serial-selftest <COMx> [秒]     相机 + 真机雷达共存自测
--ir-selftest [秒]                   红外开流自测
--ir-reopen-selftest [每轮秒]         红外重复开关自测
--sky-selftest [秒] [COMx]           点云开流 + 采集自测
--iwr-selftest [秒]                  IWR6843 真机自测
--iwr-listen [秒]                    只听 UDP，不碰雷达与 DCA
--session-selftest [秒] [卡顿毫秒]    多路会话自测（配合 fake_dca.py）
--replay-selftest <目录> [秒]        无设备回放自测
--log-serial                         记录串口收发原始字节（排障用）
```

仓库内工具：

- `tools/deploy_lite.py`：按导入表闭包生成最小发布包，按用途分层摆放，
  自带完整性自检（依赖库、Qt 插件、PE 导入表闭包）。
- `tools/check_capture.py`：采集目录对账（`sync.csv`、各数据文件帧数、深度序列、
  AVI 帧数、`camera_info.json`），只读不改文件。
- `tools/align_anchor_test.cpp`：对齐引擎回归测试（见上文）。
- `tools/dca_ping.py`：DCA1000 UDP 应答探针。
- `tools/pose/`：离线 3D 姿态估计与 3D 骨架查看。
- `tools/launcher/launcher.cpp`：发布包启动器（注入 PATH 后拉起 `bin/` 下的主程序）。

## 发布包

```bash
cmake --build build_lite
python tools/deploy_lite.py \
    --exe build_lite/RadarSystemLiteCore.exe \
    --launcher build_lite/Launcher.exe \
    --qt-bin C:/msys64/ucrt64/bin \
    --out package/RadarSystemLite-win64
```

解压后双击根目录 `RadarSystemLite.exe`（不要单独拷 `bin/` 里的 exe）：

```
RadarSystemLite.exe      启动器（挂 DLL 搜索路径后拉起主程序）
使用说明.txt
config\                  commond_official.txt / iwr6843_config.txt
tools\                   DcaNetworkSetup.exe / dca_ping.py / pose\ / 红外驱动\
bin\                     主程序 + Qt 模块 + realsense2.dll + 红外 SDK
libs\                    icu / text / image / fftw / core
plugins\                 platforms / styles / multimedia / texttospeech / imageformats
captures\  logs\         运行后生成（刷新包时保留）
```

启动器把 `bin/` 与 `libs/*` 挂到 PATH，设置 `RADAR_APP_ROOT` 指向包根，
所以 `logs\`、`captures\`、`config\` 都留在包根。默认用 Qt 的 WMF 摄像头后端，
不打包 FFmpeg 整棵编解码器树；解压后约 100 MB（zip 约 42 MB），
`bin/qt.conf` 指向 `../plugins`。

## 运行日志与性能

- 每次启动新建 `logs/RadarLog_<时间>.txt`，类别有 `APP`/`CFG`/`TX`/`RX`/`INFO`/`WARN`/`CRIT`，
  采集收尾会打印各路统计与「缺帧的对齐单元」。
- 六路同时采集时，落盘在独立写线程；串口在专用线程并按 64 KB / 8 ms 聚合，
  避免主线程渲染导致驱动缓冲溢出丢字节。
- 采集目录请放本机 SSD，不要放 U 盘、SD 卡、网络盘；笔记本接电源、高性能电源计划。
- 只需要 TI 数据时，取消视频/深度保存可显著降低 USB 与磁盘压力。

## 分支与完整版

- `lite`（当前分支）：六路同步采集 / 回放，发布包 `RadarSystemLite`。
- `master`：完整版 `RadarSystem`，额外包含 CFAR、DOA 点云、3D 视图与 TCP 点云发布。

两个版本共用 `src/` 下的串口、解析、相机同步、对齐与落盘实现（`lite` 只是去掉
CFAR/DOA/3D 并换用只算 RD 谱的 `src_lite/RdWorker`），因此采集产物格式一致。
