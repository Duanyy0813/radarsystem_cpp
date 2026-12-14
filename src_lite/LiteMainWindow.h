#pragma once

#include <QHash>
#include <QMainWindow>
#include <QQueue>
#include <QThread>
#include <QTimer>
#include <QVector>

#include <QImage>

#include "CommandSequencer.h"
#include "IrCameraController.h"
#include "RadarParser.h"
#include "RealSenseController.h"
#include "SerialManager.h"
#include "SkyRelyRadar.h"

class CameraSyncController;
class CountdownAnnouncer;
class ParseWorker;
class RdWorker;
class RecordingManager;
class Iwr6843Radar;
class Iwr6843Recorder;
class Iwr6843RdWorker;
class QCheckBox;
class QComboBox;
class QLabel;
class QPushButton;
class QSpinBox;
class QTextEdit;
class QImage;
class LiveView;

// 精简版主窗口：只做「配置雷达 → 收数据 → 出 RD 谱 → 采视频和原始数据」。
//
// 相对完整版删掉的东西：CFAR、DOA/点云、3D 视图、TCP 点云发布、低配模式
// 开关（不再需要，处理链本身只有 RD 谱），以及一套多 worker 池
// （RD 谱单帧约 8 ms，一个线程就能轻松跟上 16 fps）。
// 语音播报照旧保留：现场采集时人未必盯着屏幕，「开始采集 / 采集完成」
// 这两句是判断采集有没有真正起停的主要依据。
//
// 线程布局（每个传感器一条自己的采集线程，互不抢占）：
//   摄像头   camera-capture  帧到达打戳 + 积压判定（HighPriority）
//            camera-convert  解码 / 原始 JPEG / 预览缩放（LowPriority）
//   华为雷达 radar-serial    SerialManager 读字节 + 批聚合（HighPriority）
//            radar-parse     ParseWorker 字节 -> RadarFrame（HighPriority）
//            radar-rd        RdWorker RadarFrame -> 128x128 RD 图
//   TI 雷达  iwr6843-cli     配置命令（只在开始/停止推流时用）
//            iwr6843-udp     收 UDP 整帧（HighPriority）
//            iwr6843-rd      RD 谱（HighPriority）
//            iwr6843-writer  整帧 ADC 落盘
//   落盘     record-writer   华为帧索引 / 原始字节 / 视频 / 深度（共用：同一会话、
//                            同一块盘，且视频帧号与深度帧号必须串行对齐）
//   主线程   只有 UI + 采集开关
//
// 一条硬规矩：三路的数据（串口字节、UDP 整帧、相机帧）都不经过主线程，
// 各自从采集线程直接投给下游。界面卡多久，都只影响画面刷新，不影响采集。
class LiteMainWindow : public QMainWindow
{
    Q_OBJECT

public:
    explicit LiteMainWindow(QWidget *parent = nullptr);
    ~LiteMainWindow() override;

    // 无人值守自测（--selftest <dat>）：把录制文件按真实速率回放，等数据流稳定
    // 后自动开一次 3 秒采集，校验产物（帧数、sync.csv 行数、raw 字节数）后退出。
    // 返回码 0=通过。用于在没有雷达/摄像头的情况下验证「解析 -> RD 谱 -> 落盘」
    // 整条链路没有被精简改坏。
    void startSelfTest(const QString &datPath, int captureSeconds);
    // 多模态在线对齐自测（--align-selftest <dat> <秒>）：RealSense 双流 +
    // 华为回放 + TI 只听回放同时进一次会话，核对「只写对齐帧」的产物账：
    // 四个数据文件帧数相等且等于 sync.csv 行数，误差/偏移能逐行回算。
    void startAlignSelfTest(const QString &datPath, int captureSeconds);
    // 无人值守真机自测（--rs-selftest）：打开 RealSense、录一段 RGB+深度，
    // 核对 video.avi 帧数、depth.raw 字节数、sync.csv 的偏移与误差后退出。
    void startRealSenseSelfTest(int captureSeconds);
    // 负载自测（--rs-load-selftest <dat> <秒>）：RealSense 双流 + 雷达数据
    // 回放（约 10 MB/s）同时跑，每秒打印双方吞吐。用于在没有雷达硬件时
    // 复现「RGB + 深度 + 雷达同时工作」，判断瓶颈在相机还是在主机侧。
    void startLoadSelfTest(const QString &datPath, int seconds);
    // 真机共存自测（--rs-serial-selftest <COMx> <秒>）：开串口 -> 下发官方
    // 配置（雷达进数据模式）-> 开 RealSense 双流 -> 采样帧率。这是现场
    // 「相机 + 雷达同时开就卡」的完整复现，也是 USB 带宽修复的验收手段。
    void startSerialLoadSelfTest(const QString &port, int seconds);
    // 共存自测的采样阶段（配置完成、雷达已在推流后才进入）
    void runSerialLoadSampling(int seconds);

    // 无人值守真机自测（--iwr-selftest <秒>）：配 IWR6843 -> 启动 DCA -> 收 N 秒 ->
    // 收尾后核对 ti.bin 字节数、csv 行数、RD 出图数，然后退出。
    void startIwr6843SelfTest(int seconds);
    // 只听模式自测（--iwr-listen <秒>）：不配置雷达、不发 DCA 命令，只收 UDP，
    // 配 tools/fake_dca.py 的合成数据验证组帧/对齐/RD/落盘，雷达不在位也能跑。
    void startIwrListenSelfTest(int seconds);
    // 四路会话自测（--session-selftest <秒>）：只听模式收合成数据，然后走一遍
    // 「开始采集」，核对 TI 数据是否落进同一会话目录、csv 的 sessionOffsetMs
    // 是否以录制窗口起点（t0）为基准。没有相机/华为雷达时这是唯一能跑的
    // 端到端验证。
    // stallMs > 0 时在采集中途故意把主线程卡住这么久（模拟弹框/重绘/切分辨率），
    // 用来验证"界面卡顿不影响三路采集"——TI 那一路的帧间隔应当纹丝不动。
    void startSessionSelfTest(int seconds, int stallMs = 0);
    // 红外单路自测（--ir-selftest <秒>）：需要 Mars 真机，开流出帧后录 infrared.raw，
    // 核对字节数/帧数与 sync.csv 18 列表头，然后退出。
    void startInfraredSelfTest(int seconds);
    // 红外重复开关自测（--ir-reopen-selftest <秒>）：同一进程内 开->关->开，
    // 验证长驻会话方案下第二次开启能恢复出图、关闭期间不再转发帧。
    void startInfraredReopenSelfTest(int seconds);
    // SkyRely 单路自测（--sky-selftest <秒> [COMx]）：真机开点云 -> 只保存点云
    // 采一段 -> 核对 skyrely.dat 记录数、sync.csv 18 列表头与 sky 两列。
    void startSkyRelySelfTest(int seconds, const QString &portName = QString());
    // 采集文件夹回放自测（--replay-selftest <目录> [秒]）：按真实时间轴回放
    // 会话目录里的全部已保存通道，核对各路确实投递了帧后退出（不需要真机）。
    void startFolderReplaySelfTest(const QString &dirPath, int seconds);

protected:
    // 点云预览的鼠标交互：左键拖动旋转，滚轮缩放，双击复位视角。
    bool eventFilter(QObject *watched, QEvent *event) override;

private slots:
    void refreshPorts();
    void onConnectClicked();
    void onDisconnectClicked();

    // 雷达配置
    void startOfficialConfig();
    void stopRadar();     // 停推流（进命令模式），--rs-serial-selftest 收尾用

    // 数据源（无雷达时回放采集文件夹 / 自测回放单个 dat）
    void loadDataFile();
    void feedLoadedData();

    // 采集文件夹回放：把各路已保存的帧投进现有显示链路
    void onReplayHuawei(const QByteArray &bytes, qint64 tsMs);
    void onReplayTi(const QByteArray &adc, qint64 tsMs);
    void onReplayVideo(const QImage &image, qint64 tsMs);
    void onReplayDepth(const QImage &image, qint64 tsMs);
    void onReplayInfrared(const QImage &image, qint64 tsMs);
    void onReplaySky(const SkyRelyFrame &frame, qint64 tsMs);
    void onReplayProgress(int frame, int total);
    void onReplayStopped();

    // 摄像头
    void refreshCameras();
    void populateCameraProfiles();
    void onCameraStartClicked();
    void onRealSenseFrame(const RealSenseFrame &frame);
    void stopVideoSource();

    // 采集
    void onRecordClicked();
    void onCaptureCountdown(int remainingSec, int totalSec);

    // 数据链路
    void onSerialData(const QByteArray &data);
    void onFrameProcessed(const QImage &rdImage, qint64 frameTimestampMs,
                          int chirpCount, int sampleCount);
    void updateStatus();

    // IWR6843（TI + DCA1000）：与华为雷达完全独立的一条通道，可同时运行
    void refreshIwrPorts();
    void onIwrStartClicked();
    void onIwrStopClicked();
    void onIwrRdImage(const QImage &image, qint64 tsMs);
    void onIwrRdPeak(int x, int y, double db, bool detected, qint64 tsMs);
    void onIwrStatsText(const QString &text);
    void onIwrAligned(int dropSamples, double sharpness);

private:
    void buildUi();
    void buildDataPipeline();
    // 记住上次的端口/档位/采集选项，下次启动直接恢复；避免每次重插设备都要重选。
    void loadUiSettings();
    void saveUiSettings() const;
    // 数据标签：config/labels.txt 每行一个，界面下拉框选择，采集时写进 sync.csv 的 label 列。
    // reloadLabels() 在启动和每次开始采集前调用，文件改动无需重启程序。
    void reloadLabels();
    QString captureLabel() const;
    QString labelsFilePath() const;
    // 同一个物理串口不能被两路同时打开：华为 / SkyRely / IWR6843 三路共用
    // COM 命名空间。who 填 "huawei" / "sky" / "iwr"，返回占用者描述。
    bool portInUseElsewhere(const QString &port, const QString &who, QString *detail) const;
    // 状态栏长文本统一入口：完整文本放 tooltip，界面上按当前宽度省略显示。
    // 配合 QSizePolicy::Ignored，避免「启动摄像头后状态串变长 → 控件 sizeHint
    // 把整行撑宽 → 窗口超出 1080x720 屏幕」。
    void setStatusText(QLabel *label, const QString &text);
    void refreshStatusTexts();
    QHash<QLabel *, QString> statusTexts_;
    void logMessage(const QString &text);
    bool loadCommandFile(const QString &filePath);
    void setSerialLowLatency(bool on);
    // 采集开始/结束时要切换的两件事：摄像头是否编原始 JPEG、处理队列是否允许丢帧
    void setCaptureMode(bool on);
    // 标定模式开关：只影响预览与点云设备输出，不改已落盘的原始数据
    void applyCalibrationMode(bool on);
    QString sourceDescription() const;
    // 摄像头对齐等待队列：把 RD 结果压一小会儿，等雷达帧之后的那一帧
    // 摄像头画面上库后再配对（详见 .cpp 里的说明）
    void flushAligned();
    void deliverAlignedFrame(qint64 tsMs, const QImage &rdImage,
                             int chirpCount, int sampleCount);
    // 窗口尺寸变化时用缓存的最后一帧重画（否则缩放后画面会停在旧尺寸上）
    void resizeEvent(QResizeEvent *event) override;
    void paintVideo();
    void paintRd();
    void clearHuaweiRd();
    void paintDepth();
    void paintIwrRd();
    void paintSky();
    // 在 RD 谱上点选一个单元：换算出距离/速度，弹提示并写日志，
    // 同时在图上用方框标出该单元（图像坐标 x=距离列、y=多普勒行）。
    void onHuaweiRdCellClicked(int rangeBin, int dopplerRow);
    void onIwrRdCellClicked(int rangeBin, int dopplerRow);
    // RD 显示区域：允许只显示图像的一块（例如把华为的中间 64×64 裁成正方形），
    // 只影响预览，不改变计算与落盘。
    void showRdViewDialog();
    void applyRdViewCrop();
    // 打开下拉框选中的 RealSense（返回 false 表示 SDK/设备不可用）
    bool startRealSense();

    // IWR6843 辅助：配置文件定位、自测轮询与校验
    QString resolveIwrConfigPath() const;
    void tickIwrSelfTest();
    void verifyIwrSelfTest(const QString &dirPath, int frames, qint64 bytes);
    // 四路同步采集：IWR6843 跟着「开始采集 / 停止采集」起停，四路只存对齐后的
    // 结果，同处一个 captures/capture_<时间戳>/ 会话目录（video.avi / depth.raw /
    // huawei.dat / ti.bin），时间记录只有一份 sync.csv。
    void startIwrSessionRecording();
    void finishIwrSessionRecording(const QString &reason);
    // 本次采集会不会带上 TI 那一路（与 startIwrSessionRecording 的判断一致）。
    // 必须在 recorder_->start() 之前就知道：对齐引擎按「启用哪几路」决定配对，
    // 事后追加会让前面几组被当成"四路只配到三路"。
    bool tiWillJoinSession() const;
    QJsonObject tiParamsIfJoining() const;
    // 状态栏文字 = 统计行 + 本帧实测峰值（20 Hz 更新，读的是传感器当帧的数）
    void refreshIwrStatusLabel();
    // 四路会话自测的采样阶段与校验（校验在 record-writer 收尾之后跑，
    // 那时四路文件与 sync.csv 才都写完）
    void tickSessionSelfTest();
    void verifySessionSelfTest(const QString &sessionDir);
    // 多模态联合自测的收尾校验（在写线程全部关文件之后跑）
    void verifyAlignSelfTest(const QString &sessionDir);

    // ---- 串口与命令 ----
    SerialManager *serialManager_ = nullptr;
    QThread *serialThread_ = nullptr;
    CommandSequencer commandSequencer_;
    QVector<CommandSequencer::Item> pendingCommands_;
    bool serialLowLatency_ = false;

    // ---- 解析与处理 ----
    ParseWorker *parseWorker_ = nullptr;
    QThread parseThread_;
    RdWorker *rdWorker_ = nullptr;
    QThread rdThread_;

    // ---- 红外热像（GUIDE mini212 / Mars，独立第五路）----
    // 动态加载 SDK；回调线程 memcpy 原始 int16 + 打戳，UI 只显示最新帧。
    IrCameraController *infrared_ = nullptr;
    LiveView *infraredLabel_ = nullptr;
    QImage lastInfraredImage_;
    qint64 infraredFrames_ = 0;     // UI 侧收到的红外帧数（状态栏/自测）
    bool irSelfTest_ = false;       // --ir-selftest：收尾后校验并退出
    bool irSelfTestStarted_ = false;  // 采集是否已开起来
    int irSelfTestSeconds_ = 4;
    qint64 irSelfTestStartMs_ = 0;
    QTimer irSelfTestTimer_;
    void tickInfraredSelfTest();
    void onInfraredStartClicked();
    void verifyInfraredSelfTest(const QString &sessionDir);

    // ---- SkyRely 点云（SKY32B750 / RC7711C，独立第六路）----
    // 串口 2 Mbps；帧在工作线程里解析并画成 3D 斜视图，UI 只缩放上屏。
    SkyRelyRadar *skyRely_ = nullptr;
    LiveView *skyLabel_ = nullptr;
    QComboBox *skyPortCombo_ = nullptr;
    QPushButton *skyRefreshButton_ = nullptr;
    QPushButton *skyButton_ = nullptr;
    QLabel *skyStatusLabel_ = nullptr;
    QImage lastSkyImage_;
    QVector<SkyRelyPoint> skyPointList_;   // 最近一帧点云（UI 侧按当前视角重绘）
    double skyYawDeg_ = 35.0;              // 视角：偏航
    double skyPitchDeg_ = 40.0;            // 视角：俯仰
    double skyZoom_ = 1.0;                 // 滚轮缩放（1 = 固定显示范围）
    QPoint skyDragPos_;
    bool skyDragging_ = false;
    // 点云图只在预览节拍里重绘：数据帧照常全速收/存，渲染跟界面刷新率走。
    bool skyViewDirty_ = false;
    void renderSkyView();
    qint64 skyFrames_ = 0;       // UI 侧收到的点云帧数（状态栏/自测）
    int skyPoints_ = 0;          // 最近一帧点数
    double skyFps_ = 0.0;        // 最近一秒实际帧率
    QVector<qint64> skyStampWindow_; // 最近 1 s 的帧时刻（算 fps）
    bool skySelfTest_ = false;
    bool skySelfTestStarted_ = false;
    int skySelfTestSeconds_ = 4;
    qint64 skySelfTestStartMs_ = 0;
    QTimer skySelfTestTimer_;
    void refreshSkyPorts();
    void onSkyRelyStartClicked();
    void onSkyFrame(const SkyRelyFrame &frame);
    void updateSkyStatus();
    void tickSkySelfTest();
    void verifySkySelfTest(const QString &sessionDir);

    // ---- 摄像头 / RealSense ----
    CameraSyncController *cameraSync_ = nullptr;
    RealSenseController *realSense_ = nullptr;
    bool realSenseMode_ = false;   // 当前视频源是不是 RealSense
    QTimer cameraLiveTimer_;
    QImage lastDepthImage_;         // 最近一帧伪彩深度图
    qint64 lastDepthTsMs_ = 0;      // 该帧的 RGB 时间戳
    qint64 lastPaintedDepthTsMs_ = 0;
    double lastRsCenterM_ = 0.0;    // 画面中心距离（状态栏）
    qint64 lastDepthOffsetMs_ = 0;  // 最近一帧 RGB 与深度的时间戳差

    // 录制期暂存深度原始数据，等 recordFrameReady（RGB 的 JPEG 编码完成）
    // 到达时按时间戳取出，与 onCameraFrame 成对投递给写线程。转换线程是
    // 异步的，不能在主线程收到 SDK 帧时就直接写，否则 AVI 帧号与深度行号
    // 可能错开。队列只保留最近 12 帧（正常情况下不超过 3 帧）。
    struct DepthPayload
    {
        qint64 rgbTsMs = 0;
        qint64 depthTsMs = 0;
        int width = 0;
        int height = 0;
        double depthScale = 0.0;
        QByteArray z16;
    };
    QQueue<DepthPayload> depthQueue_;
    qint64 lastRadarFrameTsMs_ = 0;
    // 实时预览：最近一次上屏的相机帧时间戳（0=还没有画面）。
    // 与雷达帧无关 —— 预览走独立时钟，见构造函数里的说明。
    qint64 lastPaintedCamTsMs_ = 0;
    // 最近一次雷达帧对齐用的相机帧偏移与是否有画面（状态栏显示用）
    qint64 lastCamOffsetMs_ = 0;
    bool hasCamOffset_ = false;
    int lastCamFrames_ = 0;   // 上一秒的累计入库帧数（算相机实际 fps 用）
    int camStatusLogTick_ = 0; // 相机统计落日志的节拍（每秒 +1，满 10 写一条）
    void updateCameraStatus();
    int skyStatusLogTick_ = 0; // SkyRely 统计落日志的节拍（同上）

    // ---- 采集 ----
    RecordingManager *recorder_ = nullptr;
    // 语音播报（只念「开始采集 / 采集完成」两处，不念倒计时）
    CountdownAnnouncer *announcer_ = nullptr;
    bool captureStopManual_ = false;    // 提前点停止（播「采集已停止」而非「采集完成」）
    // 点击「开始采集」的墙钟时刻（ms）。采集结束后一条日志里给出：
    // 点击 -> 进入采集状态 -> 首帧落盘 各段耗时，用来判断"是不是立即开始采"。
    qint64 captureClickMs_ = 0;
    qint64 captureStopClickMs_ = 0;   // 点「停止采集」的时刻（收尾耗时的起点）

    // ---- 摄像头对齐等待队列 ----
    // 雷达帧在 T 时刻收齐，而 T 之后的摄像头帧要到 T+30~40 ms 才入库
    // （等到帧 -> 转图 -> 入缓冲）。拿到 RD 结果就立刻做最近邻，只能取到 T
    // 之前的画面，等于把每一帧视频都往前挪了半帧。这里按 FIFO 压一小会儿，
    // 等 T 之后的第一帧摄像头画面上库再配对，偏差就回到 ±半帧内。
    struct PendingAlign
    {
        QImage rdImage;
        qint64 tsMs = 0;
        int chirpCount = 0;
        int sampleCount = 0;
    };
    QQueue<PendingAlign> pendingAlign_;
    QTimer alignTimer_;
    // 等待上限：超过就不再等（摄像头掉线/卡住时不能把整条链路堵死）
    static constexpr qint64 kAlignWaitMaxMs = 120;
    static constexpr int kAlignTickMs = 10;

    // ---- 回放 ----
    class CaptureReplay *replay_ = nullptr;  // 采集文件夹回放（五路同步）
    bool replaySelfTest_ = false;
    bool replayDepthDumped_ = false;  // 自测时深度首帧只导出一次（取证用）
    qint64 lastReplayUiMs_ = 0;   // 进度文字的刷新节流
    int replaySelfTestSeconds_ = 4;
    qint64 replaySelfTestStartMs_ = 0;
    QTimer replaySelfTestTimer_;

    QTimer dataFeedTimer_;
    QByteArray loadedData_;
    qint64 loadPos_ = 0;
    // 自测模式下把回放字节同时喂给采集器，等价于真实串口来数据
    bool selfTest_ = false;
    qint64 selfTestRawBytes_ = 0;
    bool rsSelfTest_ = false; // --rs-selftest：收尾后自动校验并退出
    bool alignSelfTest_ = false; // --align-selftest：多模态在线对齐产物校验

    // ---- 界面 ----
    QComboBox *portCombo_ = nullptr;
    QComboBox *baudCombo_ = nullptr;
    QPushButton *refreshPortButton_ = nullptr;
    QPushButton *connectButton_ = nullptr;
    QPushButton *disconnectButton_ = nullptr;

    QPushButton *officialConfigButton_ = nullptr;
    QLabel *cfgStatusLabel_ = nullptr;

    QComboBox *cameraCombo_ = nullptr;
    QComboBox *cameraProfileCombo_ = nullptr; // 640x480@30 / @15 等兼容档
    QPushButton *cameraRefreshButton_ = nullptr;
    QPushButton *cameraButton_ = nullptr;
    QLabel *cameraStatusLabel_ = nullptr;

    QPushButton *infraredButton_ = nullptr;
    QLabel *infraredStatusLabel_ = nullptr;
    QCheckBox *saveInfraredCheck_ = nullptr;
    QCheckBox *saveSkyCheck_ = nullptr;

    QCheckBox *saveVideoCheck_ = nullptr;
    QCheckBox *saveRadarCheck_ = nullptr;
    QCheckBox *saveDepthCheck_ = nullptr;
    QCheckBox *speechCheck_ = nullptr;
    // 标定模式：TI/华为预览不做均值 MTI，SkyRely 走 AT+MEAN=00 不扣静目标
    QCheckBox *calibModeCheck_ = nullptr;
    QSpinBox *captureSecondsSpin_ = nullptr;
    QPushButton *recordButton_ = nullptr;
    QLabel *recStatusLabel_ = nullptr;
    QLabel *recCountdownLabel_ = nullptr;
    // 本次采集的数据标签（来自 config/labels.txt）
    QComboBox *labelCombo_ = nullptr;

    // RD 预览的显示窗口（图像坐标；空 = 全幅），与 QSettings 同步
    QRect hwRdView_;
    QRect iwrRdView_;
    QPushButton *rdViewButton_ = nullptr;
    LiveView *videoLabel_ = nullptr;
    LiveView *rdMapLabel_ = nullptr;
    LiveView *depthLabel_ = nullptr;
    QLabel *rxRateLabel_ = nullptr;
    QLabel *frameRateLabel_ = nullptr;
    QLabel *parserLabel_ = nullptr;
    QTextEdit *logText_ = nullptr;
    QPushButton *loadDataButton_ = nullptr;
    // 六路预览共用这一个 25 Hz 节拍：新帧只写进各自的缓存，真正缩放/上屏
    // 由它统一驱动。传感器信号槽里不再做 QPixmap/QImage 缩放。
    QTimer previewTimer_;

    // ---- IWR6843（TI IWR6843 + DCA1000EVM）----
    // 与华为那条链路（串口 ICLH 字节流）完全并行的第二条采集通道：
    // 配置走 CLI 串口，数据走 UDP，两套解析/落盘/RD 互不共享任何状态。
    Iwr6843Radar *iwr_ = nullptr;
    Iwr6843Recorder *iwrRecorder_ = nullptr;
    Iwr6843RdWorker *iwrRdWorker_ = nullptr;
    QThread iwrRdThread_;
    QString iwrConfigPath_;
    QComboBox *iwrPortCombo_ = nullptr;
    QPushButton *iwrRefreshButton_ = nullptr;
    QPushButton *iwrStartButton_ = nullptr;
    QPushButton *iwrStopButton_ = nullptr;
    QCheckBox *iwrSaveCheck_ = nullptr;
    QLabel *iwrStatusLabel_ = nullptr;
    LiveView *iwrRdLabel_ = nullptr;
    QString iwrStatsText_;       // 最近一次统计行（峰值要叠加在它后面，别互相覆盖）
    QImage lastIwrRdImage_;
    qint64 iwrRdFrames_ = 0;     // 收到的 RD 图数量（自测核对用）
    int iwrPeakX_ = -1;          // 最近一帧 RD 的最强单元（由 worker 直接报，不从像素反推）
    int iwrPeakY_ = -1;
    double iwrPeakDb_ = 0.0;
    bool iwrPeakDetected_ = false;   // 这个峰算不算目标（比噪声中值高 16 dB 以上）
    bool headless_ = false;      // 无界面自测：日志同时打到标准输出
    bool iwrSelfTest_ = false;
    int iwrSelfTestSeconds_ = 0;
    int iwrSelfTestPhase_ = 0;   // 0 等首帧 1 录制定时 2 等收尾
    qint64 iwrSelfTestStartMs_ = 0;
    qint64 iwrSelfTestEndMs_ = 0;
    QTimer iwrSelfTestTimer_;
    // 四路会话自测（--session-selftest）
    bool sessionSelfTest_ = false;
    bool sessionSelfTestStarted_ = false;   // 采集是否已经开起来
    int sessionSelfTestSeconds_ = 6;
    int sessionSelfTestStallMs_ = 0;      // 采集中途故意卡主线程的时长（0=不卡）
    bool sessionSelfTestStallDone_ = false;
    qint64 sessionSelfTestStartMs_ = 0;
    QTimer sessionSelfTestTimer_;

    // ---- 统计与节流 ----
    QTimer rateTimer_;    qint64 rxBytesThisSecond_ = 0;    int framesThisSecond_ = 0;
    qint64 processedFrames_ = 0;
    double parserFps_ = 0.0;
    QImage lastRdImage_;   // 缓存的最后一帧 RD 谱（resize 时重画用）
    bool huaweiRdActive_ = false; // 串口连着且链路在出数；断开时清掉 RD，防止残留谱图停留
    QImage lastCamImage_;  // 缓存的最后一帧视频预览
};
