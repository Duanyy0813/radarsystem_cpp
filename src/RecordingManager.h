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
#include "SessionSync.h"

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
// 三个开关互相独立；huawei_timestamps.csv 是华为雷达的帧索引（每帧时间戳/字节偏移），
// sync.csv 是四路对齐表 —— 这两份只要采集就写，不算"数据"。
struct RecordSaveOptions
{
    bool savePoints = true; // points.jsonl（点云版专用，精简版恒为 false）
    bool saveVideo = true;  // video.avi
    bool saveRadar = true;  // huawei.dat（只含完整帧的可回放串口字节）
    // 视频帧从哪来：
    //   false = 每个雷达帧取一张相机帧（旧行为，视频帧率 = 雷达帧率 ~15.8fps）
    //   true  = 相机帧流独立落盘（视频帧率 = 相机帧率 30fps）
    // 后者才是"忠实录像"：帧率与真实时间一致，任何播放器按 30fps 播也不会变快；
    // video_timestamps.csv 记的是视频自己的每帧时刻，与雷达帧无关。
    bool videoFromCameraFrames = false;
    // RealSense 深度原始序列（depth.raw + depth_timestamps.csv）。
    // 只有外部视频源真正有深度帧时才会写文件；普通 USB 摄像头勾了也不会产出。
    bool saveDepth = false;
};

// 写线程工作对象：JPEG 追加与 JSONL 写入都串行在这里，
// 主线程只做配对打包，不产生编码开销。
class RecordingWriter : public QObject
{
    Q_OBJECT

public slots:
    // 创建目录并按需打开 huawei.dat / huawei_timestamps.csv / points.jsonl；失败返回 false。
    // 声明为 slot 以便主线程经 BlockingQueuedConnection 调用（跨线程安全）。
    // saveRadar=false 时不建 huawei.dat，savePoints=false 时不建 points.jsonl。
    // t0Ms = 录制窗口起点（session.json 的 t0Ms），所有 *_timestamps.csv 的
    // offsetMs 都以它为基准；sync  收集本会话各模态的帧号/时间戳（可为 nullptr）。
    bool start(const QString &dirPath, bool savePoints, bool saveVideo, bool saveRadar,
               bool videoFromCameraFrames, qint64 t0Ms, SessionSyncCollector *sync);

    void saveBundle(const RecordBundle &bundle);
    // 相机帧流式落盘（videoFromCameraFrames 模式）。按到达顺序追加进 video.avi，
    // 视频帧率因此等于相机帧率，与真实时间 1:1。同时逐帧写 video_timestamps.csv。
    void saveCameraFrame(qint64 tsMs, const QByteArray &jpeg, const QSize &size);
    // 深度帧：与 saveCameraFrame 成对调用（同一个 RGB 帧）。懒创建文件，
    // 没收到过深度帧就不会留下空文件。深度有自己独立的帧号（= depth.raw 的帧序），
    // rgbFrameIdx 列记下同刻的视频帧号，两边都能查。
    void saveDepthFrame(qint64 rgbTsMs, qint64 depthTsMs, int width, int height,
                        double depthScale, const QByteArray &z16);
    // 串口原始字节追加。由主线程转发（排队连接），真正落盘发生在本写线程，
    // 主线程不做任何文件 IO —— 慢盘上原来每几 KB 一次 write 足以卡住界面。
    // 字节不直接落盘：先过整帧切片（见 RawFrameSlice.h），只有完整帧写进
    // huawei.dat，窗口首尾的残帧丢弃 —— 残帧的 chirp 数凑不满 3072，
    // 留着会让「时间戳表第 i 行 ↔ dat 第 i 帧」整体错位一格。
    void appendRaw(const QByteArray &data);
    // 收尾：合成 video.avi 收口、写 metadata.json、关闭文件、发 finished。
    // meta 由主线程组装（含原始字节数等只有主线程知道的统计）。
    void finish(const QJsonObject &meta);

signals:
    void finished(const QString &dirPath, int framesSaved);
    void ioError(const QString &text);
    // 首帧真正写进 huawei_timestamps.csv / video.avi 的时刻（写线程里打，单位墙钟 ms）。
    // 用来回答「点了采集之后，数据到底多久才开始落盘」——建目录、开文件、
    // 等下一个雷达帧、等对齐用的摄像头帧，这些都算在这段延迟里。
    void firstFrameSaved(qint64 epochMs, qint64 radarTsMs, bool withVideo);

private:
    QString dirPath_;
    QFile rawFile_;      // huawei.dat：串口整帧字节（本质检流，字节序与到达顺序一致）
    QFile huaweiCsv_;    // huawei_timestamps.csv：华为雷达的帧索引（帧号 ↔ dat 偏移）
    QFile videoCsv_;     // video_timestamps.csv：视频每一帧的采集时刻
    QFile pointsJsonl_;
    QFile depthFile_;    // depth.raw：uint16 小端、行主序、逐帧连续追加
    QFile depthCsv_;     // depth_timestamps.csv：深度帧的索引与字节偏移
    MjpegAviWriter video_;
    bool savePoints_ = true;
    bool saveVideo_ = true;
    bool videoFromCameraFrames_ = false;
    qint64 t0Ms_ = 0;                // 会话起点：offsetMs = tsMs - t0Ms
    SessionSyncCollector *sync_ = nullptr;
    // 视频帧序号按相机时间戳记账：雷达帧落盘时用 camOffsetMs 反查对应的视频帧号，
    // 这样 huawei_timestamps.csv 的 camFrameIdx 在"相机帧流"模式下依然指向正确的视频帧。
    QHash<qint64, int> videoIdxByCamTs_;
    int framesSaved_ = 0;
    // huawei.dat 的整帧切片：只让完整帧落盘（窗口首尾的残帧丢弃）
    RawFrameSlicer rawSlicer_;
    int rawFlushMb_ = 0;   // 已落盘 MB 数，跨过 1 MB 边界时 flush 一次
    int skippedBundles_ = 0; // 没有对应 raw 完整帧、因此没写 csv 的帧数
    bool firstFrameAnnounced_ = false;
    // 深度序列统计（收尾写进 metadata）
    int depthFrames_ = 0;
    qint64 depthBytes_ = 0;
    int depthWidth_ = 0;
    int depthHeight_ = 0;
    double depthScale_ = 0.0;
    qint64 maxDepthOffsetMs_ = 0; // RGB 帧与配对深度帧的最大时间差
};

// 采集管理器（主线程）：定时窗口 + 串口原始字节流式落盘 + 帧关联。
//
// 一次采集 = <exe>/captures/capture_<时间>/ 目录。四路传感器各存一个数据文件，
// 各带一份自己的时间戳表，另有一份对齐表把四路串起来：
//   video.avi              ① RGB（MJPEG，原生分辨率）
//   video_timestamps.csv   ① 视频每帧：帧号、墙钟、相对 t0 偏移
//   depth.raw              ② RealSense 深度（uint16 小端，逐帧连续）
//   depth_timestamps.csv   ② 深度每帧：帧号、墙钟、偏移、字节偏移、对应视频帧号
//   huawei.dat             ③ 华为雷达串口整帧字节（帧边界对齐，可回放）
//   huawei_timestamps.csv  ③ 华为每帧：帧号、墙钟、偏移、dat 内字节偏移
//   ti.bin                 ④ TI IWR6843 原始 ADC 整帧
//   ti_timestamps.csv      ④ TI 每帧：帧号、墙钟、偏移、bin 内字节偏移、包数、是否补零
//   sync.csv               帧同步表：每个对齐单元给出四路各自的原始帧号与对齐误差
//   session.json           会话元信息（t0、各流是否启用、指向哪几个文件）
//   metadata.json          本次采集的统计（字节数、丢帧、格式说明）
//   points.jsonl           点云（一行 = 一帧的点云，点云版才有）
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
    // 本次采集目录（captures/capture_<时间戳>）。四路同步采集时，IWR6843 的
    // 落盘目录与 session.json 都挂在这下面，所以要在 start() 之后取。
    QString dirPath() const { return dirPath_; }
    // 录制窗口起点（墙钟 ms）：四路共同时基 t0。早于它的帧不进本次采集。
    qint64 windowStartMs() const { return windowStartMs_; }

    // 记下"点击开始采集"的墙钟时刻（ms），只进 metadata，用于事后核对
    // 点击 → 录制窗口打开 → 首帧落盘 这条延迟链。0 表示非按钮触发（自测）。
    void setClickTimestamp(qint64 epochMs) { clickAtMs_ = epochMs; }

    // 本会话的帧索引收集器（四路共用，由主线程创建并持有）。
    // 必须在 start() 之前设置：写线程在 start 里就拿到这个指针。
    void setSyncCollector(SessionSyncCollector *c) { syncCollector_ = c; }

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
    // 相机帧流（videoFromCameraFrames 模式）：每帧都写进 video.avi。
    // 与雷达帧解耦——视频不再等雷达帧，帧率 = 相机帧率。
    void onCameraFrame(qint64 tsMs, const QByteArray &jpeg, const QSize &size);
    // RealSense 深度帧（与 onCameraFrame 成对、同一次 RGB 帧回调里先后调用）。
    // 两个信号都在主线程发出、投递到同一个写线程，FIFO 保证帧号严格对齐。
    void onDepthFrame(qint64 rgbTsMs, qint64 depthTsMs, int width, int height,
                      double depthScale, const QByteArray &z16);

signals:
    void recordingFinished(const QString &dirPath, int framesSaved, qint64 rawBytes);
    void statusChanged(const QString &text);
    // 每秒一次（开始瞬间也发一次）：剩余秒数 + 本次总时长，供 UI 倒计时与语音播报
    void countdownTick(int remainingSec, int totalSec);
    // 首帧真正落盘的时刻（由写线程转发）。epochMs 为写线程写入时刻，
    // radarTsMs 为该帧的雷达采集时间戳，withVideo 表示这帧是否配到了视频。
    void firstFrameSaved(qint64 epochMs, qint64 radarTsMs, bool withVideo);
    void bundleReady(const RecordBundle &bundle); // 内部：主线程 -> 写线程
    void cameraFrameReady(qint64 tsMs, const QByteArray &jpeg, const QSize &size);
    void depthFrameReady(qint64 rgbTsMs, qint64 depthTsMs, int width, int height,
                         double depthScale, const QByteArray &z16);
    void rawBytesReady(const QByteArray &data);   // 内部：主线程 -> 写线程
    void writerFinishRequested(const QJsonObject &meta);

private slots:
    void onSecondTick();
    void onWriterFinished(const QString &dirPath, int framesSaved);

private:
    void finalize();
    void pruneStalePending();
    // 首帧判定：录制起点落在该帧传输中途时，它的串口字节有一部分在窗口之外、
    // 不会进 huawei.dat，写进 huawei_timestamps.csv 只会让回放比 csv 少一帧。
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
    // 录制窗口起点（墙钟 ms）：早于它的雷达帧不计入 huawei_timestamps.csv。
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

    // 已转发的原始字节数（只在这里累加，真正写盘在写线程）。UI 与 metadata 只读。
    std::atomic<qint64> rawBytes_{0};
    int bundlesSent_ = 0;

    // 时间戳 -> 点云帧，等 frameProcessed 到达后配对。
    // 多个 ProcessingWorker 可能乱序完成，hash 配对不受顺序影响。
    QHash<qint64, PointCloudFrame> pendingCloudByTs_;

    QThread writerThread_;
    RecordingWriter *writer_ = nullptr;
    // 四路帧索引收集器（不拥有）：写线程往里记视频/深度/华为的帧号，
    // TI 那一路由 iwr6843-writer 记同一个对象，收尾后由主线程据此写 sync.csv
    SessionSyncCollector *syncCollector_ = nullptr;

    // 10 秒配不上对儿的点云帧直接丢，防泄漏（正常配对延迟 < 1s）
    static constexpr qint64 kPairTimeoutMs = 10000;
};
