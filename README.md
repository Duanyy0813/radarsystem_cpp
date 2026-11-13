# Radar Realtime Detection System (Skeleton)

This project provides a C++/Qt skeleton for:

- UI for serial port selection and connection
- Loading commands from a `.txt` file and sending selected commands
- Reading serial bytes into a buffer
- Parsing bytes into radar frame data format
- Displaying receive/processing rates in UI
- Broadcasting each processed point-cloud frame through TCP

## 配置命令下发（ACK 锁步）

命令文件（`commond/*.txt`）每行一条完整命令帧，`Send Sequence (ACK)` 按下面的规则逐条下发：

- **发一条、等一条 ACK**：只有收到该命令的响应帧才发下一条，不再依赖固定定时器。
- 响应帧格式：`FD FC FB FA | len(2,LE) | cmdLow, 0x01, status | 04 03 02 01`，
  `status == 0` 为成功，非 0 是雷达返回的错误码。
- **超时重发**：`timeout` 内没有 ACK 就先清空串口接收缓存再重发（最多 3 次）。
  这一步是必须的：雷达处于推流状态时，第一条 `OpenCmdMode` 的响应会被数据流淹没，
  官方上位机同样是「清 12 KB 缓存后重发」才成功。
- **每条命令发送前都清残留**：协议没有序号，`0x0001`（寄存器块写）在一份命令文件里出现
  十几次。若上一条的迟到 ACK 被当成本条的结果，之后每条都会错位一格，界面却全部显示
  `[OK]`，雷达实际拿到的配置是错的。所以发送前必须清空软件缓冲与驱动缓冲。
- **错误码也重试**：雷达返回非 0 错误码（例如 `SetRxChannelBit(0x0020)` 的 `0001`）
  意味着这条寄存器没写进去。寄存器没写进去数据流照样会启动，但波形/通道参数是旧的，
  表现就是「雷达启动了、结果不对」。因此所有命令的错误码都会清缓存、等 `retryDelay`
  （默认 60 ms）后重发，最多 3 次；仍失败才标记并跳过。
  `0x00FF`/`0x00FE`（进/出命令模式）失败时后续写入全部白做，日志会单独标注。
- 结束时会打印 `成功/失败（错误码 N 条，无响应 M 条）` 汇总，并逐条列出仍然失败的命令。
- 命令帧的判定与解析在 `src/CommandSequencer.*`，与串口解耦，只通过
  `writeRequested` / `drainRequested` 信号交互，可单独做单元测试。
- **读命令内容直接进日志**：`ReadVersion(0x0000)` / `ReadModuleName(0x0005)` /
  `ReadSerialNumber(0x0011)` 的响应负载（`[保留 00][len(2,LE)][ASCII]`）会解码显示，
  例如 `[CFG] 雷达版本: M1_D.6.4_P`、`[CFG] 模块名称: AD05(C)`。

## 一键完整配置（Official Config）

`Official Config (一键配置)` 按钮等价于官方上位机的 Start：加载随程序分发的
`commond_official.txt` 并立即按锁步 + 时序下发。该文件是从官方日志
`LogFile_2026_11_10_19_29_24.txt` **逐帧提取**的 42 条命令（与 `commond.txt` 字节相同，
但去掉了重复的 `OpenCmdMode`，并补上了时序标注）。

官方流程共 7 个阶段：

```
1. OpenCmdMode 进入命令模式
2. 芯片/接口初始化: SetChipCount/ChipAddress/InterfaceType/I2CBaudrate/CascadingMode/
   MCUDSRate/RegisterBitType/MCUDataWrapper/SPIProtocolMode/SPIChannels/LVDSChannels
3. 通道与设备信息: SetRxChannelBit(此固件固定返回 0001, 官方同样失败, 不影响)/
   ReadVersion/ReadSerialNumber/ReadModuleName
4. 芯片环境寄存器 seg=0, 62 条, 写两遍 (0x26 初值 / 0x24 修正值)
5. 调制校准寄存器 seg=16, 60 条, 写两遍; ★每次写完后官方等 125ms 让寄存器生效
6. 停止寄存器 seg=1 (9 条 × 2 遍) + 配置寄存器 seg=2 (143 条 × 2 遍, 分块)
7. PrepareDataTransfer + 启动寄存器 seg=3 (8 条 × 2 遍) + CloseCmdMode → 开始推流
```

时序要点（对齐官方抓包）：

- 两处 **125 ms 等待**都在校准寄存器之后（`30.306→30.431`、`30.431→30.555`），
  其余命令 0–1 ms 连发。用命令文件里的 `#delay 125` 行标注，
  `CommandSequencer::Item::preDelayMs` 按条生效，不影响其它命令的速度。
- 官方串口固定 **256000** 波特率，界面默认值已对齐（USB CDC 口会忽略波特率，
  但普通串口必须一致）。
- `commond.txt` 与官方序列逐字节比对**完全一致**（42 条对齐后 0 处差异），
  寄存器值本身没有问题；如果配置后结果仍不对，方向应放在数据侧而不是命令侧。

生成方式：`python gen_official_cmds.py`（从官方日志重新提取，含 `#delay` 标注）。

## 固定帧长（3072 chirps）

雷达每帧固定为 `128 doppler × 24 virtual-Rx = 3072` 个 chirp、每 chirp 128 采样，
是硬件常量（`RadarProtocol::kChirpsPerFrame`），**不再从数据中学习**：

- `RadarParser` 收到恰好 3072 chirps 的组立即输出，无需等待确认帧；chirp 数
  凑不齐 3072 的组（中途接入的半帧、链路丢包、frameNum 跳变）直接丢弃。
- `ProcessingWorker` 的 `geometryFor(frame)` 使用固定几何：
  `dopplerBins = 128`、`rangeBins = sampleCount`、`rangeFft = 2 × sampleCount`。
- 串口连接、命令序列结束、加载 `.dat` 回放三处仍会调用
  `ParseWorker::resetParser()`，目的是清掉配置阶段的 ACK 字节和半帧，
  与帧长无关。
- 日志每 5 秒打印一次统计：`包/尾错/负载错/帧出/帧弃 (chirp / 固定帧长)`。
  若「帧弃」一直增长而「帧出」为 0，说明链路丢包导致每帧凑不齐 3072。

## 串口专用线程（丢字节的根治方案）

雷达推流速率极高（USB CDC 下 ~10 MB/s），`readyRead → readAll` 必须在驱动
缓冲溢出前被及时处理。串口对象曾经运行在主线程，3D 点云视图（OpenGL 持续
渲染）加入后，主线程只要阻塞几毫秒驱动缓冲就溢出丢字节，表现为
ICLT 尾错风暴、帧永远凑不齐、完全无点云（真机日志显示：无 3D 的会话尾错
< 40/数百万包，带 3D 的会话尾错 2000+/20 万包）。

- `SerialManager` 现在 `moveToThread` 到专用 `QThread`（`MainWindow` 构造），
  `QSerialPort` 作为其子对象一并迁移；readyRead 与串口写全部在串口线程。
- 公开方法可从任意线程调用：跨线程时自动 `BlockingQueuedConnection` 投递，
  结果与错误信息同步带回；`isOpen()` 读原子标志。
- `drainRequested → clearInputBuffer` 经排队连接投递到串口线程，与后续
  写命令的 FIFO 顺序天然保证「先清缓存后发送」。

实测节奏对比（43 条命令）：

| 方式 | 耗时 |
| --- | --- |
| 旧：100 ms 定时轮询 | ≈ 4300 ms，且不保证雷达已处理完上一条 |
| 新：ACK 锁步 | ≈ 200–400 ms（取决于大块寄存器写入的响应时间） |

## 数据链路：从串口到落盘的开销

本程序的主线是「下发配置 → 收字节 → 解析成帧 → 落盘」，显示只是副产物。
因此这条链路上的每一次多余拷贝、每一批多余事件都会直接变成卡顿。三处改动：

1. **串口读取在串口线程内聚合**（`SerialManager::onReadyRead`）。10 MB/s 推流时
   `readyRead` 每秒触发上千次，每次都是一次跨线程投递。驱动缓冲仍在回调里立刻
   读空（不会溢出），但读到的字节先攒在 `pendingRead_`，满 64 KB 或过 8 ms 才
   作为一批发出，事件密度从千级/秒降到百级/秒。字节顺序与内容不变。
2. **`raw_serial.dat` 由写线程持有**。原先主线程每收到一批就 `QFile::write`，
   慢盘上每秒上千次写系统调用，界面立刻发顿。现在 `RecordingManager` 只累加
   计数并转发，文件由 `RecordingWriter` 在写线程打开/追加/flush；收尾用阻塞式
   投递，保证排在所有已投递批次之后，不会丢尾部。
3. **解析器用连续缓冲 + 读游标**（`RadarParser`）。原先每个 chirp 一个
   `QVector<double>`，一帧 3072 个独立小块（分配/释放各 3072 次），输出时再逐块
   拼进整帧缓冲；每个 ICLH 包还要 `pending_.remove(0, n)` 把剩余数据整体前移一次。
   现在解码直接写进一块连续采样缓冲，整帧一次 `std::move` 交给上层，消费位置用
   游标推进、整轮解析完才丢弃前缀。

真机 `raw_serial.dat`（130 MB / 153 帧）实测解析耗时：

| 每次喂入粒度 | 改动前 | 改动后 |
| --- | --- | --- |
| 4 KB（贴近真实 readyRead） | 2.10 ms/帧 | **1.16 ms/帧** |
| 16 KB | 1.88 ms/帧 | **1.27 ms/帧** |

该优化前后每帧输出的 `chirpCount` / `sampleCount` / 全部 393216 个采样的位模式
哈希完全一致，`bagsOk` / `framesDropped` / `badTails` 计数也一致。

另外两条与「不丢数据」直接相关的调整：

- 串口线程与解析线程以 `HighPriority` 启动，摄像头转换线程以 `LowPriority`
  启动。低配机上界面一次 1080p 缩放能占住 CPU 十几毫秒，数据链路排在它后面
  就会丢字节（表现为帧凑不齐 3072 chirps）。
- 解析数据由 `SerialManager::dataReceived` **直连** `ParseWorker`，不再经主线程
  中转：主线程被面板渲染占住时，解析不会被推后。
- 摄像头预览缩放按 80 ms 节流（约 12.5 fps），跳过的帧复用上一张预览。界面
  本来就只用 10 Hz 的画面，1080p→640 的平滑缩放按 30 fps 做等于白烧大半个核。

## 运行日志

每次启动都会新建一个日志文件，退出时写入结束标记：

```
<exe目录>/logs/RadarLog_2026_11_10_16_43_01.txt
```

- 文件头记录启动时间、exe 路径、Qt 版本、命令行参数、串口原始记录开关。
- 每行格式 `[yyyy-MM-dd HH:mm:ss.zzz] [类别] 内容`，类别有
  `APP`（业务流程）、`CFG`（命令下发与 ACK）、`TX`/`RX`（串口原始字节）、
  `INFO`/`WARN`/`CRIT`（Qt 自身的 qInfo/qWarning，含 `[CFAR] loaded`、`[RangeProfile]` 等）。
- 每条写入立即 flush，程序崩溃最多丢最后一行。
- 单文件上限 128 MB，超过后停止写入并在文件末尾留说明；启动时只保留最近 30 个日志文件。
- 界面日志与文件同源，不会出现“界面有、文件没有”。
- exe 目录不可写时（例如装在 Program Files）自动回退到用户 AppData 目录。

**排查串口问题**时用 `RadarSystem.exe --log-serial` 启动，会逐字节记录收发
（格式 `[TX] 发 (+0) FD FC FB FA ...`，每行 32 字节）。默认关闭，因为
256000 baud 推流约 25 KB/s，一小时接近 100 MB。

## 摄像头与雷达帧时间对齐

`Camera` 下拉框选择摄像头 → `Start Camera` 打开采集，左侧面板显示与
当前雷达帧时间对齐的画面。状态标签实时显示对齐情况：`Cam: sync Δ+12ms`
（同步模式，Δ 为匹配到的摄像头帧与雷达帧采集时刻的偏差）、`Cam: live`
（实时直通）、`Cam: off`。

同步模型（`src/CameraSync.*`）：

- **同一时钟打戳**：两路最终都换算到本机墙钟 `QDateTime::currentMSecsSinceEpoch()`。
  摄像头帧优先用驱动给的设备时间戳（`QVideoFrame::startTime()`，WMF 的
  `IMFSample` 时刻），由 `src/FrameClock.h` 用最近 90 帧的
  `(设备时刻, 到达时刻)` 拟合出「设备时钟 → 墙钟」的偏移与速率差；后端不给
  时间戳时才退回帧到达回调的时刻。雷达帧打的是「该帧原始数据被主机接收完成的
  时刻」（见下一节）。

  为什么不能用到达时刻：那一刻包含 USB 传输、驱动缓冲、系统调度的抖动，
  实测相邻帧相对 33.3 ms 理想网格的残差标准差约 5 ms、极值近 40 ms。用它
  当采集时刻，「最近邻最坏偏差 = 半帧周期」这个理论上限就不成立了——现场
  采集里出现的 `+49 ms` 首帧与零星 `±20~25 ms` 都属于这一类。

  设备时间戳本身也不能直接加常数偏移：相机实际跑 30.15fps 而驱动按 30.00
  打戳时，5 秒会累积 20 多毫秒的漂移。所以做的是带速率项的拟合，并且只在
  速率差显著（> 3σ）时才采用斜率，避免拟合噪声反向污染时间轴。
- **雷达帧时间戳的语义**：`RadarFrame::timestamp` 记的是**该帧最后一个字节被主机
  接收的时刻**，不是「解析出这一帧的时刻」。串口线程每次 `readAll()` 返回就立刻
  给这批字节打一个戳（`SerialManager::onReadyRead`，随字节带给解析线程），
  解析器按「帧尾字节落在哪一批」查出该批的到达戳当作整帧时间戳。

  原来是在 `finishFrame()` 里取 `currentDateTime()`，那是解析时刻——串口聚合
  窗口、跨线程排队、解析与 RD 计算耗时全被算进时间戳里，而且一次 `consume`
  连着出几帧时，几帧会拿到几乎相同的戳（实测 164 帧的时间戳间隔只有 2 ms，
  而真实帧周期是 58.6 ms）。一旦解析线程积压，时间戳整体后移，和摄像头帧
  的基准就错开了。

  精度是一次串口读批的长度（64 KB @ 13.5 MB/s ≈ 5 ms），且因为这个值取的是
  该批「已被读到」的时刻，它恒为真实到达时刻的上界（实测偏差 +0.2 ~ +4.9 ms，
  恒定不随负载变化）。

- **采集时刻轴匹配**：雷达帧从解析到出结果有几十~几百毫秒管线延迟，而摄像头
  几乎实时。UI 收到处理结果时，拿雷达帧的【采集时间戳】去摄像头缓冲里做
  最近邻查找——匹配发生在采集时刻轴上，管线延迟被天然抵消。
- **频率失配**：摄像头 30fps vs 雷达 ~10fps，最近邻匹配的最坏偏差是半个
  摄像头帧周期（~17ms），远小于雷达帧周期，无需插值。
- **配对的成立判据**：`frameNearest()` 用实测帧周期（相邻帧时间戳差的中位数）
  的一半作为上限，超出即判为「该时刻没有画面」，返回空图、`camOffsetMs` 记 0，
  上层把视频三列留空。这样 `frames.csv` 里不可能再出现"差了一帧半还硬配"的行。
- **录制窗口起点裁剪**：`RecordingManager` 丢弃 `radarTsMs < startTime` 的帧
  （点击瞬间已在串口管线里收齐的那一帧）。它早于窗口，且那时相机才刚切进
  录制模式，视频第一帧必然晚它一整帧以上——正是首行对齐偏差异常的来源。
  丢弃数量记在 `metadata.json` 的 `droppedBeforeWindow`。
- **缓冲管理**：只保留最近 5 秒（双上限：450 帧 / 5 s），旧帧自动淘汰。
- **回退策略**：雷达帧超过 2 秒未到（未启动 / Stop / 断开）自动退化为
  实时直通显示，雷达恢复后自动切回同步模式。

已知边界：两路时钟同为本机墙钟，若运行期间系统时间被 NTP 大幅跳变，
匹配偏差会体现在 `Δ` 标签上（正常情况 ±17ms 以内）。

依赖：`Qt6::Multimedia`（Windows 上摄像头走 WMF 后端插件，播放后端为
FFmpeg），`dist/` 已随附 `Qt6Multimedia.dll`、`multimedia/` 插件目录及
FFmpeg 运行库。MSYS2 安装：`pacman -S mingw-w64-ucrt-x86_64-qt6-multimedia
mingw-w64-ucrt-x86_64-qt6-multimedia-wmf`。

性能与格式：

- **采集格式**：启动时枚举设备支持的格式，打分优先选 `1920x1080 @ 30fps`
  （帧率权重高于分辨率），并避开 MJPG（`toImage` 要软解码，慢）。选不到
  1080p 时自动降级到最接近的格式，实际生效值打印在启动日志里
  （`[Camera] 采集格式: 1920x1080 @ 30fps (NV12)`）。
- **转换不在主线程**：`QVideoFrame::toImage()` 对 1080p 帧耗时几毫秒，
  30fps 全部堆在主线程会持续阻塞 UI 事件循环（界面卡顿主因）。帧到达后
  主线程只打戳，`QVideoFrame` 浅拷贝投递给独立转换线程（缩到 640 宽入库）。
- **积压丢帧**：转换线程滞后超过 3 帧（~100ms）就丢新帧而不是排队——
  滞后的视频帧入库会让时间戳语义失真，宁可少一帧。持续丢帧时日志会
  提示 `转换积压，已丢帧 N`。
- live 回退直通模式以 ~15fps 刷新面板（面板缩放一帧 ~0.5ms，开销可忽略）。

## 3D 点云显示（雷达位姿 → 全局坐标）

显示区从左到右依次为：**视频（同步对齐）、RD Map、3D 点云**。点云面板基于
Qt Data Visualization（Q3DScatter）实现（`src/PointCloud3DView.*`），替代原 2D
XY 渲染图：左键拖拽旋转、滚轮缩放、下拉框切换预设视角、「重载位姿」热加载配置、
「积累帧数」把最近 N 帧点云叠加显示运动轨迹。

三个面板**始终等高**：视频与 RD Map 只锁宽度（384 px，避免图像到达时横向跳变），
高度与右侧 3D 视图一起由布局分配，默认 1300×650 窗口下同为 384 px，窗口拉高时
一同长高。面板纵向策略取 `QSizePolicy::Ignored`，让 QLabel 显示 pixmap 后变化的
sizeHint 不参与布局最小尺寸计算，否则窗口最小高度会被逐帧顶高（开关摄像头时窗口
跳变的老毛病）。

**雷达坐标 → 全局坐标转换**（`src/RadarPose.*`）：点云管线输出的是雷达本地坐标
（+X 横向、+Y 俯仰、+Z 视轴/距离），显示前按安装位姿映射到全局坐标（右手 XYZ，
+Z 朝上，地面为 Z=0，单位米），配置文件 `<exe>/radar_pose.json`：

```json
"position": [0.0, 0.0, 3.0],   // 雷达在全局坐标中的安装位置
"direction": [0.0, 0.0, -1.0], // 视轴朝向（无需单位化），(0,0,-1)=垂直向下照射
"up": [0.0, 1.0, 0.0]          // 可选：滚转参考（本地 +Y 尽量贴近该方向）
```

例：吊顶安装 `position=(0,0,3)`、`direction=(0,0,-1)` 时，2 米处回波显示在
高度 1 m 的正确位置；桌面水平朝向则用 `position=(0,0,0), direction=(0,0,1)`。
绕视轴的滚转（吊顶下横向轴落在全局 -X 还是 +X）由 `up` 或 `lateral` 调整。
3D 场景中雷达安装位置以**红色标记点**绘制；全局高度 Z<0（地面以下）的点视为
穿地幽灵点滤除，仅影响显示，点云数据/TCP JSON 输出仍是雷达本地坐标。

部署注意：运行需要 `Qt6DataVisualization.dll` 与 `Qt6OpenGL.dll`（dist 已包含）。

## 定时数据采集

`Capture` 输入框指定时长（秒，默认 5），点 `Record` 开始；到时自动收尾，
中途再点一次（按钮变 `Stop Record`）可提前停止，已采集内容同样完整落盘。
状态标签实时显示剩余秒数 / 已存帧数 / 原始数据量。

**语音播报**：点 `Record` 后先朗读「开始采集」，**播完才真正开始采集**
（播报时间不计入采集时长，录音里也不会混入提示音）；采集过程中只在大字倒计时上
倒计时（最后 5 秒转红），**不播报倒计时**；采集结束朗读「采集完成」（提前停止则
「采集已停止」）。播报期间按钮显示 `Starting...`，此时再点一次即取消。右侧
`Voice` 复选框可随时开关语音，关闭后点 `Record` 立即开录。
兜底逻辑见 `src/CountdownAnnouncer.*`：引擎若 4 s 内没回报「念完」，直接开始采集，
不会把界面卡住；本机没有中文音色时朗读英文短语，完全没有音色时改用系统提示音。

每次采集生成一个目录 `<exe>/captures/capture_<时间>/`：

```
raw_serial.dat         录制窗口内的完整雷达帧（frameNum 整帧切片，首尾残帧已剔除；
                       含 ICLH 帧，可用 Load Data 回放）
frames.csv             每帧索引/时间戳/视频对齐偏差/点数（一行一帧）；
                       radarTsMs = 该帧原始数据被主机接收的时刻，
                       camOffsetMs = 视频帧时刻 − radarTsMs
points.jsonl           点云（JSON Lines，一行 = 一帧的点云，含每点 x,y,z,velocity,
                       intensity,rangeBin,dopplerBin 与帧级 sequence/时间戳）
                       —— 仅当 CFAR + 点云开启时才产出，见「低配机器与性能开关」
camera.avi             全部视频帧合成的 MJPEG AVI 视频（相机未开启则无此文件），
                       分辨率与摄像头采集格式一致（如 1920x1080）；
                       frames.csv 的 camFrameIdx 列 = 该雷达帧在视频中的帧序号
depth_u16.raw          RealSense 原始深度序列（uint16 小端、行主序、逐帧连续追加；
                       仅选 RealSense 视频源且勾「保存深度」时产出）
depth_frames.csv       深度帧索引：frameIdx（= camera.avi 帧号）、RGB/深度各自的
                       墙钟时间戳与差值、宽高、depthScale、byteOffset、帧字节数
metadata.json          采集元信息（时长、帧数、原始字节数、视频与深度格式说明）
```

设计要点（`src/RecordingManager.*`）：

- **原始字节整帧落盘**：写线程里 `RawFrameSlicer`（纯 C++ 头文件，
  `src/RawFrameSlice.h`）按 frameNum 切帧，只有凑满 3072 chirp（1536 包）的帧
  才写进 `raw_serial.dat`；录制起止落在帧中途时，残帧与游离字节直接丢弃。
  文件因此从帧首开始、到帧尾结束，每跨 1 MB flush 一次，回放兼容 `Load Data`。
  切片统计写入 `metadata.json`：`rawSerialFrames` / `rawSerialFileBytes` /
  `rawTrimmedBytes` / `rawTrimmedFrames` / `rawBadPackets`。
- **其余产物走独立写线程**：JSONL 与视频追加全在主线程会重新引入卡顿。
  主线程只做配对和打包（`QByteArray` 浅拷贝），`RecordingWriter` 在写线程
  串行保存所有帧数据与 `frames.csv`，收尾时写 `metadata.json`。
- **帧配对**：`pointCloudReady`（点云）与 `frameProcessed`（结果）对同一帧
  用相同时间戳先后到达，按时间戳哈希配对；多处理线程乱序完成不受影响。
- **视频零转码、原始分辨率**：摄像头帧在转换线程即编码为原始分辨率 JPEG
  （q90）存入同步缓冲，录制时该 JPEG 字节流直接追加进 `camera.avi`
  （纯 Qt 实现的 MJPEG AVI，无外部依赖），不解码不重编码、不经缩放，
  视频清晰度与摄像头采集分辨率完全一致；收尾时按首末帧时间戳回填实测帧率。
  保存的视频帧与界面同步显示是同一帧（最近邻匹配），`camOffsetMs` 列记录
  二者的时间偏差，空表示采集时相机未开启。
- **`frames.csv` 与 `raw_serial.dat` 逐帧一一对应**：录制起点/终点几乎必然落在
  某帧的传输中途，残帧的数据不完整，留着还会让「按 csv 行号从 raw 取帧」整体
  错开一格。`RawFrameSlicer` 在落盘前把这些残帧剔除，`RecordingManager` 也用
  「窗口内收到的字节数 < 一帧的线上字节数（3072×270 = 829,440 B）」判掉起点那一帧
  （`droppedStraddleFrame`，正常每次 1 个）；两者都只在「看到下一帧首包」时收尾，
  所以写进 raw 的帧集合与 csv 的行严格一致。收尾时最后一组即使凑满 3072 chirp
  也不写（csv 里不会有这一行），宁可少存一帧也不制造错位。
  写线程还会做两道兜底：`saveBundle` 发现 raw 里还没有对应整帧就不写 csv
  （`droppedBundlesWithoutRawFrame`），`finish` 把「串口字节已到、解析结果还在
  管线里」而多出的整帧从文件尾部截掉，文件仍停在帧边界上。
  `tools/check_capture.py` 可以把一次采集的四份产物全部对账，包括首尾是否停在帧边界。
- **视频帧源（`RecordSaveOptions::videoFromCameraFrames`）**：
  - `false`（完整版沿用）：每个雷达帧取一张相机帧，视频帧率 = 雷达帧率
    （10~16fps）。帧数少、文件小，但播放器普遍按 30fps 播 MJPEG AVI，
    5 秒录像会被播成 2~3 秒的快放，**动作出现在错误的时刻**。
  - `true`（精简版默认）：相机帧流独立落盘，视频帧率 = 相机帧率，
    时长与真实采集时间 1:1。`frames.csv` 的 `camFrameIdx` 用相机时间戳
    反查视频帧号，仍然能定位到每个雷达帧对应的画面。
    代价是文件变大（1080p q90 @30fps ≈ 4 MB/s）。

- 注意：`raw_serial.dat` 只覆盖串口实时流；`Load Data` 回放过程不会被录制。

## RealSense RGB + 深度（仅精简版）

`Camera` 下拉框的最后一项是 **RealSense（RGB + 深度）**。选中后由 Intel
RealSense SDK 2.0 同时打开 `RGB8 640×480` 与 `Z16 640×480` 两路流，
界面在「视频 / RD 谱」之外多出一块伪彩深度面板（近蓝远红，量程 3 m，
无效值深灰）。普通 UVC 摄像头与 RealSense 是并列的两个源，随时可切。
帧率按 USB 链路自适应：USB3 用 30fps，USB2 自动降到 15fps（见下面「USB 带宽」）。

**为什么动态加载而不是链 `realsense2.lib`**：本机 SDK 2.59.1 是 MSVC 构建，
工程用的是 MSYS2 UCRT64 GCC。实测链接 MSVC 导入库可以编译通过，但进程一启动
就堆损坏退出（`0xC0000374`）——两套 CRT 的导入 thunk 不兼容。
`src/RealSenseApi.h` 因此用 `LoadLibraryW` + `GetProcAddress` 只调纯 C 导出的
`rs2_*`，编译期不依赖 SDK 头文件，运行时按「exe 目录 → `RADAR_REALSENSE_DLL`
→ `%USERPROFILE%\Documents\RealSense SDK 2.0\bin\x64` → Program Files → PATH」
找 DLL。没装 SDK 的机器照样能跑，只是下拉项变成「未检测到 SDK」。

**数据链路**：`RealSenseController` 在独立线程里 `wait_for_frames`，把同一
frameset 拆成 RGB `QImage`、Z16 原始字节与伪彩图；RGB 经
`CameraSyncController::submitExternalFrame()` 注入**原有**转换线程，
于是 `camera.avi`（MJPEG）、`frameNearest()` 最近邻对齐、`frames.csv` 的
`camOffsetMs` / `camFrameIdx` 全部沿用，语义与普通摄像头完全一致。
SDK 在 Windows 上给的帧时间戳就是 OS 墙钟（实测 `SYSTEM_TIME`，数值 =
`QDateTime::currentMSecsSinceEpoch()`，最大偏差 33 ms 是传输延迟），
所以不需要 `FrameClock` 拟合设备时钟。

**深度落盘**：录制期每帧的 RGB JPEG 编码完成（`recordFrameReady`）后，
主线程成对投递 `onCameraFrame` 与 `onDepthFrame`，两者都进同一个写线程，
FIFO 保证 `depth_frames.csv` 的 `frameIdx` 严格等于 `camera.avi` 帧号。
`depth_u16.raw` 是逐帧连续追加的 uint16 小端行主序数据，
米 = 像素值 × `depthScale`（从设备 depth sensor 读，D435i 实测 0.001）。
伪彩只在界面显示，不落盘，不损失量化精度。640×480@30 约 18 MB/s。
`tools/check_capture.py` 第 8 项会把帧号、字节偏移、raw 大小、AVI 帧数、
非零深度抽样全部对账。

**验证**（需要插着 RealSense，不需要雷达/串口）：

```bash
./build_lite/RadarSystemLiteCore.exe --rs-selftest 3
# RS-SELFTEST: camera.avi=45 帧  depth=45 帧 640x480  raw=27648000 B（应 27648000）
# RS-SELFTEST: 帧号连续=1 字节偏移连续=1 帧长一致=1 ... RGB/深度最大时差=4 ms
# RS-SELFTEST: PASS
# （USB3 上是 30fps，帧数约为这里的两倍）
```

相机与雷达**同时**工作时的帧率核查（不需要雷达硬件，用录制文件按真机速率回放）：

```bash
./build_lite/RadarSystemLiteCore.exe --rs-load-selftest captures/xxx/raw_serial.dat 15
# LOAD: t= 5s  相机 交付 15/s  处理 15/s  入库 15/s  （积压 0，预览延迟 55 ms）  雷达 12 帧/s  深度滞后 0 帧
```

正常判据：相机稳定在标称帧率、积压 0、预览延迟几十毫秒；若交付数远低于标称，
说明 USB 带宽不够（见上一节）。

另有无 Qt 依赖的 SDK 自检 `tools/realsense_test.cpp`：校验 DLL 加载、设备枚举、
双流持续推进、深度非全零、时间戳就是墙钟。

### USB 带宽：为什么"相机 + 雷达一起开"画面会卡死

现场症状：单独开 RealSense 正常 30fps；一旦雷达开始推流，相机掉到 2~3 fps，
深度时间戳停滞几十秒（`RGB/深度时差` 一路涨到 -33000 ms），看起来完全卡住。
20 个逻辑核的 i5-13600K 上同样发生，所以不是 CPU。

带宽账（`rs-enumerate-devices` 显示本机相机协商到 **USB 2.1**）：

| 流 | 640×480 | 30fps | 15fps |
|---|---|---|---|
| Z16 深度 | 614 400 B/帧 | 18.4 MB/s | 9.2 MB/s |
| RGB8 彩色 | 921 600 B/帧 | 27.6 MB/s | 13.8 MB/s |
| 合计 | | **46 MB/s** | **23 MB/s** |

实测（`tools/realsense_bw_test.cpp` 探针，只取帧不处理）：USB2 上双流 30fps 单跑能稳在
30/30，也就是整条总线被吃到 46 MB/s。雷达串口还要十几 MB/s，两者相加必然超，
于是相机先掉帧、深度流先停。用 `--rs-load-selftest` 做对照（相机 + 雷达数据
回放 10 MB/s，走同一套解析/RD 路径）：主机侧完全跟得上，相机稳在 15/15、
积压 0、预览延迟 50 ms —— 瓶颈确认在 USB，不在代码。

本机拓扑（`Get-PnpDeviceProperty DEVPKEY_Device_Parent` 逐级上溯）：

    RealSense D435i ─┐
                     ├─ 通用 USB 集线器 (Genesys GL850, 05E3:0610) ─ USB3 根集线器 ─ xHCI
    雷达串口 COM10 ──┘

两者挂在**同一个 USB 2.0 集线器**下，共享那一条 480 Mbps；相机 30fps 已经
吃满它，雷达再推数据必然互相挤。把相机直插主板 USB3 口（不经过这个集线器）
即可恢复 30fps，串口继续用集线器也够。

处理方式（`RealSenseController`）：

- 启动时读 `RS2_CAMERA_INFO_USB_TYPE_DESCRIPTOR`，是 USB2 就把双流降到 15fps
  并在日志里写明原因，给串口留出 23 MB/s 余量；
- 运行中每 3 s 统计实际出帧率，连续 3 个窗口低于标称 60% 写一条带宽告警；
- 深度帧若比 RGB 旧超过 500 ms（带宽被抢光时深度流先停），该帧只发 RGB、
  不写深度，避免 `depth_frames.csv` 出现错位行；
- 状态栏 `SDK 交付 / 处理`，以及两者之差（积压）：交付本身小=相机没出帧
  （带宽），交付大而处理小=主机跟不上（软件）。

要恢复 30fps 就把相机换到 USB3 口 + USB3 数据线（D435i 原装线是 USB3，
普通 Type-C 充电线只有 USB2），或把雷达串口挪到另一个 USB 控制器。

修复前后的真机对照（同一台机器、同一个 USB2 口、雷达在 COM10 推流）：

| | 修复前 | 修复后（15fps 档） |
|---|---|---|
| 相机帧率 | 2~3 fps | 15 fps 稳定 |
| 预览延迟 | 277~3519 ms | 55~80 ms |
| RGB/深度时差 | 一路涨到 -33 000 ms | 0（深度滞后 0 帧） |
| 雷达帧率 | 15 帧/s | 15~16 帧/s |

复跑命令：`RadarSystemLite.exe --rs-serial-selftest COM10 12` → PASS。

## 精简版 RadarSystemLite（只做配置 / 解析 / 视频与 RD 谱采集）

同一份仓库里编出第二个可执行文件，面向"只要视频 + RD 谱 + 原始数据"的现场：

| | RadarSystem（完整版） | RadarSystemLite（精简版） |
| --- | --- | --- |
| 雷达参数配置 / 继续 / 暂停 | ✔ | ✔ |
| 数据解析、串口线程、批聚合 | ✔ | ✔（同一份代码） |
| 实时视频 + RD 谱显示 | ✔ | ✔ |
| CFAR / DOA / 点云 / 3D 视图 | ✔ | ✘ |
| TCP 点云发布 | ✔ | ✘ |
| 采集开始/结束语音播报 | ✔（念完才开录） | ✔（与采集同时进行，不等待） |
| 采集：视频 / 雷达原始数据独立开关 | 视频恒开 | 两个复选框分别控制 |
| Qt 模块依赖 | Widgets + SerialPort + Network + Multimedia + DataVis3D + TextToSpeech | Widgets + SerialPort + Multimedia + TextToSpeech |

精简版复用完整版已验证的实现：`SerialManager`（串口线程 + 批聚合）、
`CommandSequencer`（ACK 锁步 + `#delay` 时序）、`RadarParser`/`ParseWorker`、
`CameraSync`（时间对齐 + MJPEG）、`RecordingManager`（落盘、写线程）。
两个版本的 `captures/` 产物格式完全一致，用同一套脚本可读。

### RD 通道的三处优化

`src_lite/RdWorker.*` 只保留 RD 谱计算，并顺带砍掉原本只为点云服务的开销：

1. **去掉发射阵元相位补偿**：多普勒 FFT 后按阵元乘的补偿因子模为 1，
   乘不乘都不改变 |X|²，而 RD 谱只累加功率。原实现每帧要做
   16 × 128 × 128 = 262144 次 sin/cos，全是为 DOA 准备的复相位。
2. **不分配多普勒立方体**：24×128×128 的 `Complex`（6.3 MB/帧）原本要传给测角，
   精简版没有下游，连分配都省了。
3. **距离 FFT 直接写 FFTW 缓冲**：加窗与补零都在 `fftw_malloc` 的输入缓冲里完成，
   省掉"填 vector → 拷进缓冲 → 结果拷回 vector"两次往返（3072 chirp × 384 点）；
   归一化与 Jet 着色也合成一遍直写 `scanLine`，不再产出 16384 个 double 的中间数组。

缓冲布局用 `[vr][r][d]`（多普勒维连续）：最热的多普勒 FFT 每次取连续 2 KB，
而不是按 49 KB 跨步取 128 个数。

### 验证

`dump_lite`（离线工具，未入库）用真机 `raw_serial.dat` 的 40 帧做等价性比对：

```
等价性: 40 帧，RD 图哈希差异 0 帧 -> 完全一致
性能（单线程顺序处理，不含解析/落盘/排队）:
  完整版 CFAR 关:  956.0 ms 共 40 帧，单帧 23.90 ms
  精简版 RdWorker:  707.0 ms 共 40 帧，单帧 17.68 ms  (26.0% 更快)
```

程序内置自测入口（不需要雷达和摄像头，用录制文件走完整链路并校验产物）：

```bash
./build/RadarSystemLiteCore.exe --selftest path/to/raw_serial.dat 3
# SELFTEST: 帧数=47  frames.csv=47 行  raw=38983680 B（喂入 40755200 B，剔除 1771520 B / 完整帧 47）
# SELFTEST: 产物 raw=1 csv=1 avi=0 points=0  RD谱=128x128
# SELFTEST: PASS
```

自测校验：落盘帧数 == `frames.csv` 行数 == `rawSerialFrames`、`raw_serial.dat`
从 `ICLH` 帧首开始、`rawSerialFileBytes` 等于文件实际大小、`rawTrimmedBytes`
等于「喂入字节 − 文件字节」（首尾残帧已剔除）、没勾选的内容没有生成文件、
RD 谱是 128×128。

另一个入口 `--rs-selftest [秒数]` 走真机 RealSense（见上面的 RealSense 章节），
核对 `camera.avi` 帧数 == `depth_frames.csv` 行数 == `depth_u16.raw` 帧数，
以及帧号/字节偏移连续、深度值非全零、RGB 与深度时间戳同源。
`--rs-load-selftest <raw.dat> [秒数]` 则在相机双流之上叠加雷达数据回放，
每秒打印相机交付/处理/入库/积压与雷达帧率，用来验证两者共存。
`--rs-serial-selftest <COMx> [秒数]` 是同一场景的真机版：开串口 → 下发官方
配置（雷达进数据模式）→ 开相机 → 采样，结束时把雷达切回命令模式。
这是「相机 + 雷达同时开就卡」这个问题的验收用例。

### 摄像头对齐：为什么精简版一开始偏了半帧

同一个 `CameraSync`，精简版的 `frames.csv` 里 `camOffsetMs` 却系统性偏负。
拿现场采集（16 fps 雷达 + 30 fps 相机）实测：

```
完整版    : min -18  p5 -16  median  0  p95 +16  max +25
精简版    : min -50  p5 -38  median -22  p95  -8  max  -6
```

原因是**配对时机**，不是时间戳：摄像头帧到达打戳后还要走
`toImage + JPEG 编码`（录视频时 10~35 ms）才入缓冲，而精简版的 RD 链路
（解析 1.4 ms + RD 17.7 ms）比完整版（含 CFAR 约 40 ms）短一截。
拿到 RD 结果就立刻做最近邻时，缓冲里只有雷达帧**之前**的画面，
最近邻只能往前取，等于每帧视频都被提前了小半帧，且偏差随转换耗时抖动。

修法是把 RD 结果压进一个小队列，等「时间戳 ≥ 雷达帧」的摄像头画面上库
再配对（`LiteMainWindow::flushAligned`，由 `frameCaptured` 信号推进，
上限 120 ms 防卡死）。这样候选帧两侧都有，偏差回到理论上限 ±半个相机周期：

```
转换延迟 25 ms：旧 median -20（-37..-5）  新 median 0（-16..+16）
转换延迟 35 ms：旧 median -31（-47..-15） 新 median 0（-16..+16）
```

代价是 RD 显示与落盘配对晚 30~40 ms（相机 30 fps，一帧 33 ms），
写盘在独立线程，不影响采集窗口。

另一半偏差来自雷达帧时间戳本身（见上文「雷达帧时间戳的语义」）：旧实现在
`finishFrame()` 里取解析时刻，真机上平均偏晚约 5 ms、抖动 −4 ~ +14 ms。
改成按串口到达时刻打戳后，这一项变成恒定的 +2.4 ms 上界，抖动归零。

### 采集时的流畅性保证

- 开始/结束播报复用完整版 `CountdownAnnouncer`（Qt TextToSpeech，中文音色）；
  与完整版不同，**播报与采集同时进行**——精简版只录 MJPEG 视频、没有音轨，
  提示语不会混进录像，而"开始采集"要念一秒多，等它等于每次采集都白白
  多出一段点下去没反应的时间。语音开关不勾时完全不发声。
- 采集期间 RD 队列**不丢帧**（`setKeepAllFrames(true)`），平时只追最新一帧 —— 
  数据完整性优先，而 RD 单帧 17.7 ms 远低于 63 ms 帧间隔，不存在积压。
- 落盘全部在写线程，主线程只做打包；串口原始字节由写线程持盘（每 1 MB flush）。
- 界面刷新按 80 ms 节流，RD 图与视频预览的重绘只影响观感，不影响采集内容。

### 发布包：只带真正会被加载的文件，并按用途分类摆放

`tools/deploy_lite.py` 不用 windeployqt，而是从导入表递归求闭包，再按用途把
DLL 分到 `bin/` 与 `libs/*/`：

```bash
cmake --build build_lite
python tools/deploy_lite.py \
    --exe build_lite/RadarSystemLiteCore.exe \
    --launcher build_lite/Launcher.exe \
    --qt-bin C:/msys64/ucrt64/bin \
    --out package/RadarSystemLite-win64
```

生成的目录（根目录只有三个文件）：

```
RadarSystemLite-win64/
  RadarSystemLite.exe      启动器，双击这个
  使用说明.txt
  commond_official.txt     一键雷达配置读的官方序列（65 行，含 #delay）
  bin/                     RadarSystemLiteCore.exe + Qt6*.dll + qt.conf
  libs/icu/                ICU：Unicode 与本地化数据（占一半体积）
  libs/text/               glib / harfbuzz / freetype / graphite2 / pcre2 / intl / iconv
  libs/image/              jpeg / png / zlib / zstd / brotli / bz2
  libs/fftw/               FFTW3
  libs/core/               gcc / stdc++ / winpthread / double-conversion / md4c
  plugins/platforms|styles|multimedia|texttospeech|imageformats/
```

#### 为什么需要一个启动器

Windows 的加载器只按「exe 所在目录 → 系统目录 → 当前目录 → PATH」查找静态
导入的 DLL，**子目录不会自动被搜索**；MinGW 又不支持 delay-load，没法让主
程序在 `main()` 之后再补解析依赖（静态导入在 `main` 之前就绑定了）。所以想
把 DLL 分类进子目录，就必须有一个能在 PATH 生效之前跑起来的入口。

`tools/launcher/launcher.cpp` 只做四件事：

1. 把 `bin/` 与 `libs/` 下每个子目录挂到 PATH 最前面；
2. 设 `RADAR_APP_ROOT` 指向包根；
3. 把工作目录设到包根；
4. `CreateProcess` 拉起 `bin/RadarSystemLiteCore.exe`，透传命令行参数与退出码
   （`--selftest` 的输出和返回码照常可用）。

它不链接 Qt，并用 `-static` 完全静态链接 C/C++ 运行时（只用
`-static-libgcc -static-libstdc++` 不够，`std::wstring` 会拉进
`libwinpthread-1.dll`），所以自身只依赖 KERNEL32 / USER32 / UCRT。

启动器与主程序都被链接成 **GUI 子系统**（`WIN32_EXECUTABLE ON`）。默认的 CUI
子系统双击运行时，Windows 会先给进程分配一个控制台窗口 —— 那个黑框与程序
功能无关，只是「这是个控制台程序」的外在表现。改成 GUI 之后双击不再弹窗，
代价是入口换成 `WinMain`：启动器自己实现了 `WinMain`（参数一律从
`GetCommandLineW()` 取原文，中文路径安全），主程序则交给 Qt 的
`Qt6::EntryPointPrivate` 把 `main()` 转发过去 —— 设置 `WIN32_EXECUTABLE` 后
`Qt6::Core` 会自动链接它并把 `main` 重命名为 `qMain`，源码不用改。
`--selftest` 的输出不受影响：从终端启动时标准句柄照常继承，只是程序不再拥有
专属控制台，建议把输出重定向到文件（cmd 对 GUI 程序也不会等它结束）。

`libs/` 下的分类目录是启动器**运行时枚举**的，不是硬编码 —— 增删分类不必改
启动器，只要新目录建在 `libs/` 下就会自动挂上 PATH（生成 FFmpeg 版包时
`libs/ffmpeg` 就是这么生效的）。

`RADAR_APP_ROOT` 是为了让 `logs/`、`captures/`、`selftest_ui.png` 与
`commond_official.txt` 留在包根，而不是跟着 exe 掉进 `bin/` 里。
`src/AppPaths.h` 统一解析：有该变量就用它，没有就退回
`applicationDirPath()` —— 所以在源码目录直接构建运行（`build_lite/`）行为不变。

`qt.conf` 放在 `bin/` 下，内容是 `Plugins = ../plugins`（Qt 以 exe 所在目录
为基准解析相对路径）。没有它 Qt 会去 Qt 安装目录找插件，发布包里不存在。

windeployqt 按「Qt 模块」拷贝依赖，会把整棵 FFmpeg 编解码器树一起带进来
（x265 / aom / rav1e / SVT-AV1 / x264 / jxl / librsvg / gnutls，约 139 MB）——
那是 `QMediaPlayer` / `QMediaRecorder` 解码、编码媒体文件才需要的。精简版只用
`QCamera` + `QMediaCaptureSession` + `QVideoSink` 取帧，再用 `QImage::save()`
自己编 JPEG、手写 MJPEG AVI，完全不经过 FFmpeg。

| | windeployqt | deploy_lite.py |
| --- | --- | --- |
| 文件数 | 131 | 43 |
| 包体积 | 536 MB | 84 MB（zip 34 MB） |
| DLL 个数 | 114 | 32 |
| 根目录 | 114 个 DLL 平铺 | 3 个文件 + `bin/` `libs/` `plugins/` |

摄像头后端：Qt 6 在 Windows 上默认加载 ffmpeg 后端，同时也提供
`multimedia/windowsmediaplugin.dll`（WMF）。两者都实现了 `QCamera` /
`QImageCapture` / `QMediaCaptureSession`，只保留 WMF 时 Qt 会自动回退
（实测日志 `Available backends QList("windows")`），所以整棵 FFmpeg 树都能去掉。

若某台机器的摄像头驱动在 WMF 下有问题，加 `--media-backend ffmpeg` 重新生成，
会连带打包 FFmpeg 后端（体积回到 220 MB 左右）；两个插件都在时 Qt 优先用 ffmpeg。

包内只保留 6 个插件，都在 `plugins/` 下：`platforms/qwindows`、
`styles/qmodernwindowsstyle`、`multimedia/windowsmediaplugin`、
`texttospeech/qtexttospeech_sapi`、`imageformats/qjpeg`、`imageformats/qico`。
`tls/`、`networkinformation/`、`generic/`（触摸）、`imageformats/qgif`、
`qtexttospeech_mock` 都不需要。

`D3Dcompiler_47.dll` 也已去掉：Qt6 的 D3D11 RHI 走系统自带的
`C:\Windows\System32\d3dcompiler_47.dll`（Win8 起必备），不再需要随包分发。

## Build (MSYS2 UCRT64)

Run these commands inside **MSYS2 UCRT64 shell**:

```bash
pacman -S --needed mingw-w64-ucrt-x86_64-toolchain mingw-w64-ucrt-x86_64-cmake mingw-w64-ucrt-x86_64-qt6-base mingw-w64-ucrt-x86_64-qt6-serialport mingw-w64-ucrt-x86_64-qt6-multimedia mingw-w64-ucrt-x86_64-qt6-multimedia-wmf mingw-w64-ucrt-x86_64-qt6-datavis3d mingw-w64-ucrt-x86_64-qt6-speech
cmake -S . -B build -G Ninja
cmake --build build                  # 三个目标一起编
cmake --build build --target RadarSystemLite   # 只编精简版主程序
./build/RadarSystem.exe
./build/RadarSystemLiteCore.exe      # 精简版主程序（发布包里改名放入 bin/）
```

倒计时语音播报依赖 `Qt6::TextToSpeech`（Windows 下走系统 SAPI 音色，
中文播报需要系统装有中文语音包，如 `Microsoft Huihui`）。部署时需随 exe 复制
`Qt6TextToSpeech.dll` 与 `texttospeech/qtexttospeech_sapi.dll`（`dist/` 已包含；
另需 `libstdc++-6.dll`、`libgcc_s_seh-1.dll`、`libwinpthread-1.dll` 三个 MinGW 运行库）。

## TCP Point Cloud Output

- **默认关闭**：界面勾选 `Publish Cloud (TCP)` 后才在 `0.0.0.0:9000` 监听，
  未勾选时既不监听也不做 JSON 序列化（现场大多用不到，省下来的都是纯开销）。
- 每处理一帧发送一行紧凑 JSON（客户端未连接时直接返回，不做序列化）。
- Message type is `point_cloud_frame`.
- Each frame includes `sequence`, `timestamp`, `chirpCount`, `sampleCount`, and `points`.
- Each point includes `x`, `y`, `z`, `velocity`, `intensity`, `rangeBin`, and `dopplerBin`.

## Radar Parse Interface

- Data structures: `RadarFrame`, `PointCloudPoint`, `PointCloudFrame`
- Parser class: `RadarParser::consume(const QByteArray &raw)`
- Current parser is a demo protocol parser and can be replaced by your radar protocol.

## Fast CFAR Config

- 检测器为二维 OS-CFAR（有序统计 CFAR），参数从运行目录的 `fastcfar.json` 加载。
- 构建时会把 [config/fastcfar.json](/c:/msys64/home/duan/radar/radarsystem/config/fastcfar.json) 复制到运行目录 `build/fastcfar.json`。
- 门限系数不再手调，而是由目标虚警率 `pfa` 按 OS-CFAR 解析式反解：
  `Pfa(T) = ∏_{i=0}^{k-1} (N-i)/(N-i+T)`，用几何二分求 `T`。

| 字段 | 含义 |
| --- | --- |
| `method` | `os`（默认）或 `ca`。`ca` 仅用于对比，门限用 `T = N(Pfa^(-1/N) - 1)` |
| `guard_doppler` / `guard_range` | 多普勒向 / 距离向保护单元数 |
| `train_doppler` / `train_range` | 单侧训练单元数，参考单元总数 `N = (2(g+t)+1)² - (2g+1)²` |
| `rank_index` | 显式指定阶次（1 起算），`-1` 表示由 `rank_ratio` 推导 |
| `rank_ratio` | `k = round(rank_ratio · N)`，默认 0.75 |
| `pfa` | 目标虚警概率，默认 `1e-4` |
| `alpha` | `>0` 时直接作为门限系数，覆盖 `pfa` 推导值（用于与旧结果对齐） |
| `min_train_ratio` | 边界处有效训练单元占比下限，低于该值不做判决 |
| `per_quadrant` | `true` 时四个子窗各自取 OS 后取最大（OSGO，抗强目标遮蔽） |

实现要点：
- 多普勒维经 `fftShift` 后是周期轴，边界按循环取值，消除两侧各 `winD` 个 bin 的盲区；距离维非周期，窗口在边界自然截断。
- 边界 CUT 只要有效训练单元达标就照常判决，并按实际的 `N`、`k` 重新计算门限系数。
- CFAR 作用在线性功率图上，不使用按全局最大值归一化的显示数据。
- 启动时日志会打印 `N`、`k` 和实际生效的门限系数，便于核对。
- 如果配置文件缺失或格式错误，程序会回退到内置默认值并输出日志。

## 低配机器与性能开关

真机上跑得动，不代表换一台低配电脑也跑得动。下面几处原本是每帧都在付的钱，
现在要么删掉、要么按需关闭：

- **删掉每帧 640×640 的 2D 点云图**（`buildXYCloudImage` → `buildPointCloud`：
  现在只做 DOA 空间谱搜索和点云生成，不再建 QImage、画抗锯齿边框/十字/圆点）。
  3D 视图上线后这张图已经没有消费者，却每帧还要画一遍并把 1.6 MB 位图跨线程
  传给界面。RD 图也改成只渲染一次（原来 `buildRdImage` 画一张、`processPending`
  又用 `selectedDetect` 画一张覆盖掉）。
- **RD 图行指针直写**：`QImage::setPixel` 逐像素改 `scanLine` + `QRgb*`，
  输出逐像素一致。
- **界面渲染节流**：RD 谱图与摄像头预览最多 10 Hz 重绘（`uiPaintIntervalMs_`）。
  缩放一帧 1080p 预览是本函数里最贵的一步，而人眼对 10 Hz 以上的变化不敏感。
- **3D 场景重建节流**：两次 `resetArray` 至少间隔 80 ms，间隔内的帧只进
  `history_`，由 pending 定时器把最新状态画出来 —— 降负载但不丢最后一帧。
- **点云发布默认关闭**：见上一节。

### CFAR + Point Cloud 总开关（默认关闭）

界面状态行上的 `CFAR + Point Cloud` 复选框是低配机上**最有效**的一个开关，
它砍的不是渲染而是计算本身：

| 勾选状态 | 处理链 | 界面 | 采集产物 |
| --- | --- | --- | --- |
| 不勾（默认） | 距离 FFT + 多普勒 FFT + 功率累加，**不做 CFAR、不做 DOA** | 摄像头画面 + RD 谱图（无检测标红） | `camera.avi` + `raw_serial.dat` + `frames.csv` + `metadata.json` |
| 勾选 | 再加 OS-CFAR 检测 + DOA 空间谱搜索 + 点云 | 三面板（视频 / RD / 3D 点云） | 上述 + `points.jsonl` |

关闭时省掉的具体工作（都在 `ProcessingWorker` 里，靠"不要输出就整段跳过"实现，
不是加 if 判断后再算一遍）：

- `fastCfar2D` 整段不跑（真机配置下约 5.5 ms/帧）；
- `dopplerCube` 不再分配、不再写回（24 通道 × 128 × 128 个复数，每帧 6.3 MB 的随机写）；
- `buildPointCloud` 的 DOA 空间谱搜索不跑（约 5.5 ms/帧），`pointCloudReady`
  信号不再发出；
- 3D 视图（`Q3DScatter`）直接隐藏 —— 低配机通常只有软件 OpenGL，连场景都不建；
  原位换成一块说明面板。
- 采集端 `RecordingWriter::start(path, savePoints=false)` 不创建 `points.jsonl`，
  `metadata.json` 里 `pointCloud` 写 `"disabled"`，`frames.csv` 的 `pointCount` 恒为 0。

实测（单线程、真机 `raw_serial.dat` 各 25 帧）：**1166 ms → 895 ms**
（每帧 46.6 ms → 35.8 ms，省 10.8 ms/帧，与阶段计时里 CFAR 5.4 + DOA 5.5 吻合）。

注意：`points.jsonl` 的有无在 `Record` 按下时就定下来了，采集中途切换开关
只影响下一场采集（界面会打一行提示）。

`Low-spec mode` 复选框（默认关闭）给更低一档的手段：

- **隔帧处理**：每 2 帧只处理 1 帧，DSP 负载直接减半。**录制期间自动恢复全帧**
  （以 `RecordingManager::isRecording()` 为准），否则 `points.jsonl` /
  `frames.csv` 会缺帧。
- RD / 摄像头刷新降到 5 Hz，3D 重建间隔 200 ms。

改动前后用同一份真机数据做了等价性验证（`git HEAD` 版本 vs 当前版本，
两份 `captures/*/raw_serial.dat` 各 25 帧）：**逐帧检测单元数、`hits`、点云点数、
RD 图像素 FNV 哈希完全一致**；单线程 25 帧总耗时 1210 ms → 1186 ms
（省的是 QPainter 与重复渲染，DOA/CFAR 本身没有动）。

## 处理链性能（CPU 占用）

真机 15.8 fps、每帧 3072 chirps × 128 samples、128×128 RD、约 500 个检测点时，
优化前后的对比（同一份 `captures/*/raw_serial.dat`，同一份 CFAR 配置）：

| 指标 | 优化前 | 优化后 |
| --- | --- | --- |
| 一帧墙钟（多核并行） | 61.1 ms | **21.4 ms** |
| 一帧 CPU 秒（单核口径） | 84.1 ms | **54.7 ms** |
| 15.8 fps 常驻占用 | ≈1.33 核 | **≈0.86 核** |

一帧的耗时构成（优化后）：

| 阶段 | 墙钟 | 说明 |
| --- | --- | --- |
| CFAR 2D | 5.4 ms | 16384 个 CUT，按多普勒行分块并行 |
| 多普勒 FFT + fftShift | 6.7 ms | 3072 次 128 点 FFT，主要是数据搬运 |
| 距离 FFT | 1.5 ms | 3072 次 256 点 FFT（FFTW_MEASURE 计划） |
| 慢时间去均值 | 1.4 ms | 逐 [阵元, 距离 bin] |
| DOA 空间谱 + 2D 点云图 | 5.4 ms | 2209 个角度 × 24 阵元 |
| RD 图渲染 | 0.1 ms | 128×128 Jet 色图 |

做了三件事（都不改变检测结果，见下）：

1. **CFAR 顺序统计换成两级桶选择**。OS-CFAR 每个 CUT 要在 600 多个训练单元里找
   3/4 分位，`std::nth_element` 占整帧 75%。功率恒为非负，而正 float 的位模式与
   数值同序，于是按「指数 + 尾数高位」分桶（512 × 64），桶序即大小序，逐桶累加
   定位分位数所在桶，桶内再做一次精确 `nth_element`。实测约 3 倍，且结果与
   `nth_element` 逐位一致。
2. **CFAR 按多普勒行分块并行**，每线程只写自己那一段 `detect`（行间距正好一条
   cache line），无锁；训练单元收集从逐元素 `push_back` 改成按行 `memcpy` 连续区间，
   缓冲用 `float`。
3. **DOA 空间谱二维分块**。原来每个点都把 424 KB 导引库从内存重读一遍（500 点
   = 215 MB/帧），改成「点块 8 × 角度块」遍历后，导引与阵元数据都留在 L1/L2 复用；
   导引矢量预先取共轭并压成 float，内层展开成实部/虚部的乘加。

另外：摄像头的原始分辨率 JPEG 只在录制期间编码（1080p q90 约 5 ms/帧，30 fps 下
白白烧掉 0.15 核），非录制状态只产预览图。

等价性由两个离线程序保证（`scratch_*` 里的临时工程，未入库）：
`cfar_equiv` 对 6 种 CFAR 配置 + 4 种退化输入逐单元比较新旧判决图（零差异）；
`dump_old` / `dump_new` 用同一份真机 `raw_serial.dat` 跑完整链路，25 帧的检测数
与点云数完全相同。

## FFTW 线程安全（闪退的根因）

`FFTW_MEASURE` 把一帧的 FFT 提速明显，但 FFTW 的 planner 不是线程安全的：
「唯一线程安全的例程是 fftw_execute，且它**不得与 planner 并发**」。本工程链接的是
3.3.5 系列 DLL，没有 `fftw_make_planner_thread_safe()`。之前每个处理线程用
`thread_local` 缓存自己的计划，6 个 worker 在首帧同时建计划，正好踩中两条禁忌，
现场表现为**首个完整帧到达后直接闪退**：崩溃模块要么是 `libfftw3-3.dll`
（0xc0000005），要么是 `ntdll` 的堆损坏（0xc0000374）。

现在的约定（`src/ProcessingWorker.cpp` 顶部注释同样写了）：

- 计划**进程级共享**，每个长度只建一次；
- 建计划持写锁、`fftw_execute_dft` 持读锁，两者永不重叠；
- 执行用 new-array 接口，各线程带自己的 `fftw_malloc` 缓冲（对齐一致），
  不再让多个线程抢同一对数组；
- `ProcessingWorker::warmUpFft()` 由主线程在起 worker 之前预热 128（多普勒）与
  256（距离）两种长度，运行期没有 planner 活动，读锁不会被打断。

验证：6 线程用真机 `raw_serial.dat` 同时跑处理链（每轮 37 帧 × 8 轮），
改造前 6/6 崩溃，改造后 6/6 通过；单帧耗时与改造前持平（21.3 ms，499 点/帧）。

## Main Files

- `src/MainWindow.*`: UI, command loading/sending, rate display
- `src/SerialManager.*`: serial open/close/read/write
- `src/DataBuffer.h`: byte buffer helper
- `src/RadarParser.*`: parser interface and demo implementation
- `src_lite/LiteMainWindow.*`: 精简版主界面（配置 / 摄像头 / 采集 / 视频 + RD 谱）
- `src_lite/RdWorker.*`: 精简版处理线程，只算 RD 谱
- `src/CameraSync.*`: 摄像头采集 + 时间戳环形缓冲 + 与雷达帧的最近邻对齐
- `src/FrameClock.h`: 设备时间戳 → 墙钟的换算（滑窗拟合偏移与速率差，纯头文件，
  无 Qt 依赖；`tools/frameclock_test.cpp` 可离线跑）
- `src/RealSenseApi.h`: librealsense2 C API 的 `LoadLibrary`/`GetProcAddress`
  动态加载层（绕开 MSVC 导入库与 MinGW CRT 冲突；纯 C++、无 Qt 依赖）
- `src/RealSenseController.*`: RealSense 双流采集线程、Z16 伪彩（65536 项查表）、
  帧时间戳解析、按 USB 链路自动选帧率、深度滞后与带宽告警
- `tools/realsense_bw_test.cpp`: USB 带宽探针（只 wait_for_frames + 数帧号，
  不做任何图像处理），用来测这条链路到底能给到多少 fps
  （精简版专用）；`tools/realsense_test.cpp` 可脱离 Qt 离线跑 SDK 自检
- `src/RawFrameSlice.h`: 串口字节的整帧切片（按 frameNum 分组，只让完整帧进
  `raw_serial.dat`；纯头文件，无 Qt 依赖；`tools/rawslice_test.cpp` 可拿真机 raw 离线跑）
- `src/RecordingManager.*`: 采集落盘（两个版本共用；`RecordSaveOptions` 控制存什么）
- `src/AppPaths.h`: 解析「程序根目录」（`RADAR_APP_ROOT` → 退回 exe 目录），
  让日志/采集/配置在分类布局下仍落在包根
- `tools/launcher/launcher.cpp`: 发布包启动器（注入 PATH、拉起 bin/ 下的主程序）
- `tools/deploy_lite.py`: 生成最小发布包（导入表闭包 + 按用途分类 + 插件白名单，`--media-backend`）
- `tools/check_capture.py`: 采集产物核查（逐包扫 `raw_serial.dat`，与 `frames.csv`、
  `camera.avi`、`metadata.json` 对账；含 RealSense 深度序列的帧号/字节偏移/
  帧数一致性检查；只读，不改文件）
- `docs/使用说明-Lite.txt`: 现场使用说明的源文件（打包时复制为 `使用说明.txt`）
