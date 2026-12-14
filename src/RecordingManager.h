#pragma once

#include <QByteArray>
#include <QDateTime>
#include <QDir>
#include <QFile>
#include <QHash>
#include <QImage>
#include <QJsonObject>
#include <QObject>
#include <QStringList>
#include <QThread>
#include <QTimer>
#include <QVector>

#include <atomic>

#include "PointCloudTypes.h"
#include "RawFrameSlice.h"
#include "SessionAlign.h"

// 单帧采集包：雷达处理结果 + 与该帧采集时刻对齐的视频帧。
// 经排队连接送到写线程，所以需要注册成 metatype（QByteArray/QVector 浅拷贝）。
struct RecordBundle
{
    int index = 0;               // 采集内序号（按到达顺序）
    qint64 radarTsMs = 0;        // 雷达帧采集时间戳（墙钟 ms）
    qint64 sequence = 0;         // 全局帧序号
    // 与雷达帧时间对齐的视频帧：原始分辨率 JPEG（MJPEG AVI 直接纳此字节流，
    // 不解码不重编码，视频清晰度 = 摄像头采集分辨率）
    QByteArray camJpeg;
    int camWidth = 0;
    int camHeight = 0;
    bool hasCam = false;
    qint64 camOffsetMs = 0;      // 视频帧时间 - 雷达帧时间
    int pointCount = 0;
    int chirpCount = 0;
    int sampleCount = 0;
    QVector<PointCloudPoint> points;
};
Q_DECLARE_METATYPE(RecordBundle)

// 极简 MJPEG AVI 封装器（纯 Qt，无外部依赖）。
// 帧到达即将 JPEG 字节追加进 'movi' 列表（零转码）；close() 时回填 RIFF 尺寸、
// 总帧数与实测帧率（由首末帧时间戳推导），并写出 idx1 索引。
// 相机帧跟随雷达帧率（~10fps），产物为 video.avi，绝大多数播放器可播。
class MjpegAviWriter
{
public:
    // width/height 必须与写入的 JPEG 一致（来自摄像头帧的实际尺寸）
    bool open(const QString &path, int width, int height);
    // tsMs 为该视频帧的采集时间戳，用于收尾时估算帧率；返回帧序号（0 起），-1 失败
    int addFrame(const QByteArray &jpeg, qint64 tsMs);
    // 回填头字段 + 写 idx1 + 关闭；没有任何帧则删除文件返回 true
    bool close();

    bool isOpen() const { return file_.isOpen(); }
    int frameCount() const { return frames_; }
    int width() const { return width_; }
    int height() const { return height_; }
    double fps() const { return fps_; }

private:
    QFile file_;
    int width_ = 0;
    int height_ = 0;
    int frames_ = 0;
    quint32 maxChunkSize_ = 0;
    qint64 firstTsMs_ = -1;
    qint64 lastTsMs_ = -1;
    double fps_ = 10.0;
    struct IdxEntry { quint32 offset; quint32 size; };
    QVector<IdxEntry> idx_;

    // 固定头布局里各回填点的文件偏移
    static constexpr qint64 kRiffSizePos = 4;
    static constexpr qint64 kAvihMicroSecPerFramePos = 32;
    static constexpr qint64 kAvihTotalFramesPos = 48;
    static constexpr qint64 kAvihSuggestedBufferPos = 60;
    static constexpr qint64 kStrhScalePos = 128;
    static constexpr qint64 kStrhRatePos = 132;
    static constexpr qint64 kStrhLengthPos = 140;
    static constexpr qint64 kStrhSuggestedBufferPos = 144;
    static constexpr qint64 kMoviListSizePos = 216;
    static constexpr qint64 kMoviFourccPos = 220; // idx 偏移的参考原点
};

// 一次采集要保存哪些内容。精简版（只做视频 + RD 谱）用它关掉视频或原始雷达数据。
// 三个开关互相独立。不管开哪几个，落盘的都是「对齐之后」的结果：四路按基准
// 模态的帧节奏抽稀，只有四路都配上的那一组才写文件。
struct RecordSaveOptions
{
    bool savePoints = true; // points.jsonl（点云版专用，精简版恒为 false）
    bool saveVideo = true;  // video.avi
    bool saveRadar = true;  // huawei.dat（只含完整帧的可回放串口字节）
    // 视频帧从哪来：
    //   false = 每个雷达帧取一张相机帧（旧行为，视频帧率上限 = 雷达帧率）
    //   true  = 相机帧流独立进入对齐（视频按自己的帧率参与配对）
    // 无论哪种，写进 video.avi 的都只是被对齐选中的那些帧。
    bool videoFromCameraFrames = false;
    // RealSense 深度原始序列（depth.raw）。只有外部视频源真正有深度帧时才有内容。
    bool saveDepth = false;
    // 相机实际帧周期（ms，0=未知）。对齐引擎用它给视频/深度通道起锚：
    // 30 fps 相机(33 ms) 与 15 fps(67 ms) 的「最慢通道」不是同一个，
    // 用固定默认值会让前 ~0.5 s 锚在错的一路上，整段开头十几帧被丢。
    double videoPeriodHintMs = 0.0;
    // 红外热像原始序列（infrared.raw，int16 小端 256×192/帧）。独立于相机/深度。
    bool saveInfrared = false;
    // SkyRely 点云原始帧（skyrely.dat，自描述记录：SKYR + 长度 + 分辨率 + 设备帧）
    bool saveSky = false;
    // RealSense 标定 JSON（内参/外参/深度单位），非空时写 camera_info.json。
    // 姿态估计/点云反投影需要它；UVC 摄像头没有，留空即可。
    QString cameraInfoJson;
    // 本次采集的数据标签（由界面从 config/labels.txt 选择）。
    // 写进 sync.csv 最后一列 label（每行重复同一个值，行级自包含，
    // 事后按行过滤/切片不用再去别处找标签）。空标签写空列。
    QString label;
};

// 写线程的一次性配置。参数多了用一个结构传，免得位置参数越排越长。
struct RecordWriterConfig
{
    QString dirPath;
    qint64 t0Ms = 0;                // 会话起点：sync.csv 的 offsetMs = tsMs - t0Ms
    bool savePoints = false;
    bool saveVideo = false;
    bool saveRadar = false;
    bool saveDepth = false;
    bool saveInfrared = false;
    bool saveSky = false;
    bool videoFromCameraFrames = false;
    double videoPeriodHintMs = 0.0;  // 见 RecordSaveOptions::videoPeriodHintMs
    QJsonObject tiParams;           // 空 = 本次没有 TI 那一路
    QString cameraInfoJson;         // 见 RecordSaveOptions::cameraInfoJson
    QString label;                  // 见 RecordSaveOptions::label
};

// 写线程工作对象：四路帧先在对齐引擎里配对，配上了才写文件。
//
// 为什么把 TI 也收进这条线程：对齐要求「四路一起提交」—— 一组里只要有一路
// 拿不出帧，另外三路就不能写（否则文件帧数对不上）。分散在两个线程里就得做
// 跨线程的指令往返和回滚，代价远大于把 8 MB/s 的 TI 挪个线程。
//
// 落盘产物（会话根目录，四路帧数严格相等，第 i 帧就是第 i 个对齐单元）：
//   video.avi / depth.raw / huawei.dat / ti.bin
//   sync.csv     每个对齐单元一行：时刻 + 四路各自的时刻与误差
class RecordingWriter : public QObject
{
    Q_OBJECT

public slots:
    // 建目录、开 sync.csv、初始化对齐引擎。声明为 slot 以便主线程经
    // BlockingQueuedConnection 调用（跨线程安全）。
    bool start(const RecordWriterConfig &cfg);

    void saveBundle(const RecordBundle &bundle);
    // 相机帧流式落盘（videoFromCameraFrames 模式）。按到达顺序进对齐引擎。
    void saveCameraFrame(qint64 tsMs, const QByteArray &jpeg, const QSize &size);
    // 深度帧：与 saveCameraFrame 成对进对齐引擎。
    void saveDepthFrame(qint64 rgbTsMs, qint64 depthTsMs, int width, int height,
                        double depthScale, const QByteArray &z16);
    // 串口原始字节：先过整帧切片（见 RawFrameSlice.h），完整帧才进华为通道的
    // 待配对队列；窗口首尾的残帧丢弃。
    void appendRaw(const QByteArray &data);
    // TI 整帧 ADC。由 Iwr6843Recorder 在会话模式下转发过来（它自己不再写文件）。
    void saveTiFrame(const QByteArray &frame, qint64 tsMs, int packetsInFrame, bool gapFilled);
    // 红外热像整帧（int16 小端原始 A/D）。进红外通道参与配对。
    void saveInfraredFrame(qint64 tsMs, const QByteArray &raw, int width, int height);
    // SkyRely 点云整帧（完整 55 AA 设备帧）。范围/速度分辨率随帧记录。
    void saveSkyFrame(qint64 tsMs, const QByteArray &raw, float rangeRes, float velRes);
    // 收尾：flush 对齐引擎（把还能凑出的组写完）、关所有文件、写 metadata。
    void finish(const QJsonObject &meta);

signals:
    void finished(const QString &dirPath, int framesSaved);
    void ioError(const QString &text);
    // 第一个对齐单元真正写进文件的时刻（写线程里打，单位墙钟 ms）。
    // 用来回答「点了采集之后，数据到底多久才开始落盘」。
    void firstFrameSaved(qint64 epochMs, qint64 radarTsMs, bool withVideo);

private:
    // 一个对齐单元落盘：四路各写一帧 + 写一行 sync.csv
    void commitGroup(const SessionAligner::Group &g);
    void openSyncCsv();
    void writeSyncRow(const SessionAligner::Group &g);
    void closeAll();

    RecordWriterConfig cfg_;

    QFile rawFile_;      // huawei.dat：串口整帧字节（按帧边界切好，只写对齐选中的）
    QFile pointsJsonl_;
    QFile depthFile_;    // depth.raw：uint16 小端、行主序、逐帧连续追加
    QFile tiFile_;       // ti.bin：TI 原始 ADC 整帧连续追加
    QFile infraredFile_; // infrared.raw：int16 小端、行主序、逐帧连续追加
    QFile skyFile_;      // skyrely.dat：SKYR 记录（长度 + 分辨率 + 设备原始帧）
    QFile syncCsv_;      // sync.csv：对齐结果时间戳（唯一的时间记录）
    MjpegAviWriter video_;

    SessionAligner align_;
    // huawei.dat 的整帧切片：只让完整帧进队列（窗口首尾的残帧丢弃）
    RawFrameSlicer rawSlicer_;
    // 切好但还没等到雷达解析结果（时间戳）的整帧字节，按到达顺序
    QVector<QByteArray> huaweiFrameQueue_;
    int rawFlushMb_ = 0;      // 已落盘 MB 数，跨过 1 MB 边界时 flush 一次
    int skippedBundles_ = 0;  // 没有对应整帧字节、因此没进对齐的雷达帧数

    int groupsSaved_ = 0;     // 对齐单元数 = 四路文件各自的帧数
    bool firstGroupAnnounced_ = false;
    bool syncHeaderWritten_ = false;

    // 深度序列统计（收尾写进 metadata）
    qint64 depthBytes_ = 0;
    int depthWidth_ = 0;
    int depthHeight_ = 0;
    double depthScale_ = 0.0;

    // TI 统计
    int tiFramesIn_ = 0;      // 收到的 TI 帧数
    qint64 tiBytes_ = 0;      // 写进 ti.bin 的字节
    int tiGapFrames_ = 0;     // 补过零的坏帧
    qint64 tiFirstTsMs_ = 0;
    qint64 tiLastTsMs_ = 0;

    // 红外统计
    qint64 infraredBytes_ = 0;
    int infraredWidth_ = 0;
    int infraredHeight_ = 0;

    // SkyRely 统计
    qint64 skyBytes_ = 0;
    int skyFrames_ = 0;

    int huaweiFrames_ = 0;    // 写进 huawei.dat 的帧数
    qint64 huaweiBytes_ = 0;
};

// 采集管理器（主线程）：定时窗口 + 串口原始字节流式落盘 + 帧关联。
//
// 一次采集 = <exe>/captures/capture_<时间>/ 目录。四路传感器各存一个数据文件，
// 并且**只存对齐之后的结果** —— 四路按基准模态的帧节奏抽稀，只有四路都配上的
// 那一组才写盘，所以四个文件的帧数严格相等、第 i 帧就是第 i 个对齐单元：
//   video.avi              ① RGB（MJPEG）
//   depth.raw              ② RealSense 深度（uint16 小端，逐帧连续）
//   huawei.dat             ③ 华为雷达串口整帧字节（帧边界对齐，可回放）
//   ti.bin                 ④ TI IWR6843 原始 ADC 整帧
//   infrared.raw           ⑤ 红外热像 int16 小端原始 A/D 整帧（256×192）
//   skyrely.dat            ⑥ SkyRely 点云：SKYR 记录头 + 设备原始帧（变长）
//   sync.csv               对齐结果时间戳：一行 = 一个对齐单元，各路各自的时刻与误差
//   采集目录里只有上述数据文件 + sync.csv，不再写任何说明性文件（metadata
//   / session / ti_metadata 等）。t0 由每行 tsMs - offsetMs 反推。
//   points.jsonl           点云（一行 = 一帧的点云，点云版才有；跟着对齐单元走）
//
// 只有 sync.csv 一份时间记录：因为每一路的第 i 帧都属于第 i 个对齐单元，
// 逐帧再记一份时间戳是冗余的。要某一刻的数据，取 sync.csv 第 i 行的时刻，
// 然后四路各取第 i 帧即可。
//
// 帧关联：ProcessingWorker 对每帧先后发 pointCloudReady（点云）和
// frameProcessed（结果 + 时间戳）。两者用相同时间戳，管理器按时间戳把点云
// 挂到对应的处理结果上；视频帧（原始分辨率 JPEG）由 MainWindow 在同步显示时
// 从 CameraSyncController 取最近邻顺路喂入，打包成 RecordBundle 投递写线程。
class RecordingManager : public QObject
{
    Q_OBJECT

public:
    explicit RecordingManager(QObject *parent = nullptr);
    ~RecordingManager() override;

    bool isRecording() const;
    // 本次采集目录（captures/capture_<时间戳>）。
    QString dirPath() const { return dirPath_; }
    // 录制窗口起点（墙钟 ms）：四路共同时基 t0。早于它的帧不进本次采集。
    qint64 windowStartMs() const { return windowStartMs_; }

    // 记下"点击开始采集"的墙钟时刻（ms），只进 metadata，用于事后核对
    // 点击 → 录制窗口打开 → 首帧落盘 这条延迟链。0 表示非按钮触发（自测）。
    void setClickTimestamp(qint64 epochMs) { clickAtMs_ = epochMs; }

public slots:
    // durationSec: 采集时长（秒），到点自动收尾；提前调用 stop() 也完整落盘。
    // savePoints=false 时不产出 points.jsonl（CFAR/点云关闭的轻量采集）。
    bool start(int durationSec, const QStringList &metaNotes, bool savePoints = true);
    // 精简版入口：按选项决定保存哪些内容（视频 / 原始雷达数据）
    bool start(int durationSec, const QStringList &metaNotes, const RecordSaveOptions &options);
    void stop();

    // 串口原始字节（串口线程直接调用，不经过主线程）。
    //
    // 这条流是 10 MB/s 级的，主线程每转一次就要排一个事件；更糟的是主线程
    // 一旦被界面卡住（弹框/重绘），字节就在事件队列里排队，落盘时间轴跟着抖。
    // 现在由串口线程直接调这里：只做一次原子判断 + 一次投递，真正写盘在写线程。
    // 因此本函数是**线程安全**的，且只允许在串口线程或主线程调用。
    void onRawSerial(const QByteArray &data);
    // 点云（先到，按时间戳暂存等处理结果）
    void onPointCloudReady(const PointCloudFrame &frame);
    // 雷达帧处理结果 + 对齐视频帧 JPEG（后到，触发打包落盘）
    void onRadarFrameProcessed(int pointCount, qint64 frameTsMs,
                               const QByteArray &camJpeg, int camWidth, int camHeight,
                               bool hasCam, qint64 camOffsetMs);
    // 无点云的采集入口（精简版）：帧元信息直接给，不经过点云配对。
    // 与 onRadarFrameProcessed 的差别只是 points.jsonl 不会写、pointCount 恒为 0。
    void onRadarFrame(int chirpCount, int sampleCount, qint64 frameTsMs,
                      const QByteArray &camJpeg, int camWidth, int camHeight,
                      bool hasCam, qint64 camOffsetMs);
    // 相机帧流（videoFromCameraFrames 模式）：每帧都进对齐引擎。
    // 与雷达帧解耦——视频不再等雷达帧。
    void onCameraFrame(qint64 tsMs, const QByteArray &jpeg, const QSize &size);
    // RealSense 深度帧（与 onCameraFrame 成对、同一次 RGB 帧回调里先后调用）。
    // 两个信号都在主线程发出、投递到同一个写线程，FIFO 保证帧号严格对齐。
    void onDepthFrame(qint64 rgbTsMs, qint64 depthTsMs, int width, int height,
                      double depthScale, const QByteArray &z16);
    // TI 整帧 ADC。Iwr6843Recorder 在会话模式下直接转发到这里（任意线程可调），
    // 和另外三路进同一个写线程参与配对。
    void onTiFrame(const QByteArray &frame, qint64 tsMs, int packetsInFrame, bool gapFilled);
    // 红外热像整帧（任意线程可调，帧从 SDK 回调线程经 UI 转发到这里）。
    void onInfraredFrame(qint64 tsMs, const QByteArray &raw, int width, int height);
    // SkyRely 点云整帧（任意线程可调，串口/UI 转发到这里）。
    void onSkyFrame(qint64 tsMs, const QByteArray &raw, float rangeRes, float velRes);
    // 本次采集有没有 TI 那一路（由 startIwrSessionRecording 在 start 之后告知）
    void setTiParams(const QJsonObject &params) { tiParams_ = params; }
    bool tiEnabled() const { return !tiParams_.isEmpty(); }
    // 本次实际启用了哪几路（对齐引擎按这个决定配对，不能照 UI 勾选状态猜：
    // 自测回放没有串口打开，但 huawei.dat 确实在写）
    const RecordSaveOptions &options() const { return options_; }

signals:
    void recordingFinished(const QString &dirPath, int framesSaved, qint64 rawBytes);
    void statusChanged(const QString &text);
    // 每秒一次（开始瞬间也发一次）：剩余秒数 + 本次总时长，供 UI 倒计时与语音播报
    void countdownTick(int remainingSec, int totalSec);
    // 首个对齐单元真正落盘的时刻（由写线程转发）。epochMs 为写线程写入时刻，
    // radarTsMs 为该组基准帧的采集时间戳，withVideo 表示这组是否配到了视频。
    void firstFrameSaved(qint64 epochMs, qint64 radarTsMs, bool withVideo);
    void bundleReady(const RecordBundle &bundle); // 内部：主线程 -> 写线程
    void cameraFrameReady(qint64 tsMs, const QByteArray &jpeg, const QSize &size);
    void depthFrameReady(qint64 rgbTsMs, qint64 depthTsMs, int width, int height,
                         double depthScale, const QByteArray &z16);
    void tiFrameReady(const QByteArray &frame, qint64 tsMs, int packetsInFrame, bool gapFilled);
    void infraredFrameReady(qint64 tsMs, const QByteArray &raw, int width, int height);
    void skyFrameReady(qint64 tsMs, const QByteArray &raw, float rangeRes, float velRes);
    void rawBytesReady(const QByteArray &data);   // 内部：主线程 -> 写线程
    void writerFinishRequested(const QJsonObject &meta);

private slots:
    void onSecondTick();
    void onWriterFinished(const QString &dirPath, int framesSaved);

private:
    void finalize();
    void pruneStalePending();
    // 首帧判定：录制起点落在该帧传输中途时，它的串口字节有一部分在窗口之外、
    // 不会进 huawei.dat，参与对齐只会让首组凑不出来。
    // 返回 true 表示这一帧应当丢弃。chirps/samples 为 0（未知帧长）时判不了，按不丢处理。
    bool firstFrameStraddles(int chirps, int samples, qint64 frameTsMs);

    bool recording_ = false;
    // onRawSerial 会被串口线程直接调用，判定与首条日志都走这些原子量
    std::atomic<bool> accepting_{false};   // 是否处于采集窗口（跨线程可见的 recording_）
    std::atomic<bool> rawStarted_{false};  // 首条原始字节是否已到达（只用于打一条时序日志）
    qint64 clickAtMs_ = 0;        // 点击「开始采集」的时刻（0=非按钮触发）
    qint64 firstFrameSavedMs_ = 0; // 首帧落盘时刻（ms，0=还没落盘）
    QTimer expireTimer_;    // 到时自动收尾
    QTimer ticker_;         // 100 ms 轮询剩余时间，秒数变化时才对外报（见 .cpp）
    QDateTime startedAt_;
    QDateTime expireAt_;
    int durationSec_ = 0;   // 本次采集总时长，倒计时播报用
    int lastTickSec_ = -1;  // 上一次已播报的剩余秒数（去重用）
    // 录制窗口起点（墙钟 ms）：早于它的雷达帧不参与在线对齐。
    // 点击瞬间可能已有一帧在串口管线里收齐，它的采集时刻在窗口之外，
    // 而摄像头此刻才刚切进录制模式，视频第一帧必然晚它一整帧以上 ——
    // 放进来的话首行就是一条"偏差超半个帧周期"的假对齐。
    qint64 windowStartMs_ = 0;
    int droppedBeforeWindow_ = 0;
    // 首帧结构性裁剪：录制起点几乎必然落在某个雷达帧的传输中途，那一帧的字节
    // 有一部分在窗口之外、不会进 huawei.dat。见 .cpp 里的注释。
    bool firstBundleChecked_ = false;
    int droppedStraddle_ = 0;
    QString dirPath_;
    QStringList metaNotes_;
    bool savePoints_ = true;        // false 时本次采集不产出 points.jsonl
    RecordSaveOptions options_;     // 本次采集的保存内容（视频 / 原始雷达数据）
    QJsonObject tiParams_;          // TI 那一路的参数（空 = 本次没有 TI）

    // 已转发的原始字节数（只在这里累加，真正写盘在写线程）。UI 与 metadata 只读。
    std::atomic<qint64> rawBytes_{0};
    int bundlesSent_ = 0;

    // 时间戳 -> 点云帧，等 frameProcessed 到达后配对。
    // 多个 ProcessingWorker 可能乱序完成，hash 配对不受顺序影响。
    QHash<qint64, PointCloudFrame> pendingCloudByTs_;

    QThread writerThread_;
    RecordingWriter *writer_ = nullptr;

    // 10 秒配不上对儿的点云帧直接丢，防泄漏（正常配对延迟 < 1s）
    static constexpr qint64 kPairTimeoutMs = 10000;
};
