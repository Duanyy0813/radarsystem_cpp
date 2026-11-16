#pragma once

#include "FrameClock.h"

#include <QByteArray>
#include <QImage>
#include <QMutex>
#include <QObject>
#include <QSize>
#include <QStringList>
#include <QThread>
#include <QVector>
#include <atomic>

class QCamera;
class QCameraFormat;
class QMediaCaptureSession;
class QVideoSink;
class QVideoFrame;

// 视频帧转换工作对象：QVideoFrame::toImage() 对 1080p 帧要几毫秒，
// 30fps 全部堆在主线程会持续阻塞 UI 事件循环（界面卡顿的主因）。
// 本对象 moveToThread 到独立线程，经排队连接收帧，产出两份数据：
//   - preview：缩到 kStoreWidth 的预览图（UI 显示，省内存）
//   - jpeg：原始分辨率 JPEG（数据采集合成视频用；MJPEG AVI 直接纳
//     JPEG 字节，无需解码重编码，全程不损失采集分辨率）
class CameraFrameConverter : public QObject
{
    Q_OBJECT

public slots:
    // frame 拷贝是浅拷贝（引用共享），跨线程传帧代价可忽略
    void convert(const QVideoFrame &frame, qint64 tsMs);
    // 外部视频源（RealSense）直接送 QImage 进来，走同一套「预览缩放 + 录制
    // JPEG 编码」管线，保证 video.avi、huawei_timestamps.csv 的语义与普通摄像头一致。
    void encode(qint64 tsMs, const QImage &image);
    // 外部视频源送来的**已经压缩好**的 JPEG/MJPEG 字节流（RealSense 的 MJPEG
    // 模式）。与 encode() 的区别是这里不做 q90 重编码：录制时原样透传进 AVI，
    // 只额外解码一次供预览。带宽与 CPU 两头都省（见 RealSenseApi.h 的 FormatMJPEG）。
    void encodeJpeg(qint64 tsMs, const QByteArray &jpeg);

public:
    // 是否处于录制状态。只有录制才需要原始分辨率 JPEG（合成 MJPEG AVI 用），
    // 平时每帧编码 1080p q90 要 5 ms 左右，30fps 下白烧 0.15 核 CPU。
    // 用原子量而不是排队调用：主线程随时可切，转换线程无锁读取。
    void setRecordMode(bool on) { recordMode_.store(on, std::memory_order_relaxed); }

signals:
    void converted(qint64 tsMs, const QImage &preview,
                   const QByteArray &jpeg, const QSize &imageSize);

private:
    void process(qint64 tsMs, const QImage &img);
    // 预览缩放节流 + 发 converted。两路（重编码 / 透传）共用的收尾。
    void emitWithPreview(qint64 tsMs, const QImage &img, const QByteArray &jpeg);
    std::atomic<bool> recordMode_{false};

    // 预览缩放节流。1080p→640 的平滑缩放每帧要几毫秒，而界面按 30 Hz 取最新帧；
    // 40 ms（25 fps）足够这块预览面板用，同时把「预览图比当前时刻旧多少」压到
    // 40 ms 以内 —— 原来 80 ms 一档，叠在相机驱动的内部缓冲上就成了能被看出来的
    // 滞后。间隔内的帧复用上一张预览（不能留空：空图会让上层判定"本帧无视频"，
    // 录像漏写帧）。
    QImage lastPreview_;
    qint64 lastPreviewMs_ = 0;
    static constexpr qint64 kPreviewIntervalMs = 40; // 25 fps
};

// 采集线程工作对象：摄像头帧的「到达处理」独立成一个线程。
//
// 相机后端（WMF）把帧交给 QVideoSink 之后，原本的三件事 —— 打时间戳、
// 积压判定、投递转换线程 —— 都在主线程做。界面一卡（弹框、大面积重绘、
// 拖动改尺寸），这些帧就在主线程事件队列里排队：采集节拍被 UI 的忙碌程度
// 绑架，另外两路（华为雷达 / TI 雷达）也会被同一段卡顿波及。
//
// 现在这三件事跑在 camera-ingest 线程里，两种视频源都汇到这里：
//   · UVC 摄像头：QVideoSink::videoFrameChanged 排队过来
//   · RealSense：由 submitExternal 排队过来（SDK 抓帧本来就另有线程）
// 主线程只负责「把最新预览画出去」，卡顿不再影响采样的时间轴。
class CameraIngestWorker : public QObject
{
    Q_OBJECT

public:
    // pending/dropped 由控制器持有：转换线程完成一帧会减 pending，
    // 这里只读-判断-自增，跨线程用原子量，不加锁。
    CameraIngestWorker(std::atomic<int> *pending, std::atomic<qint64> *dropped,
                       QObject *parent = nullptr);

    // 重置帧时钟（每次 start 都从"当前相机"重新拟合设备时钟与墙钟的换算）
    void resetClock() { frameClock_.reset(); }

public slots:
    void onVideoFrame(const QVideoFrame &frame);
    void onExternalFrame(qint64 tsMs, const QImage &image);
    // 外部源的压缩字节流（RealSense MJPEG）：只做积压判定，不碰像素
    void onExternalJpegFrame(qint64 tsMs, const QByteArray &jpeg);

signals:
    // 直投转换线程（排队），不经过 UI
    void frameReady(const QVideoFrame &frame, qint64 tsMs);
    void imageReady(qint64 tsMs, const QImage &image);
    void jpegReady(qint64 tsMs, const QByteArray &jpeg);
    void clockUpdated(bool deviceClock, int deviceFrames, double ppm, int arrivalFrames);
    void info(const QString &text);

private:
    // 积压判定：转换线程还在忙就丢这一帧，宁可少一帧也不能让时间戳掺进排队延迟
    bool admit();

    std::atomic<int> *pending_;
    std::atomic<qint64> *dropped_;
    FrameClock frameClock_;
    qint64 droppedSeen_ = 0;
    int framesSeen_ = 0;
    static constexpr int kMaxPending = 3;    // 30fps 下允许 ~100ms 的转换滞后
    static constexpr int kClockReportEvery = 60;
};

// 摄像头采集 + 时间戳环形缓冲。
//
// 同步模型（与雷达帧对齐的核心）：
// - 摄像头帧到达时立刻用系统墙钟打时间戳（QDateTime::currentMSecsSinceEpoch，
//   与 RadarParser 给雷达帧打的 QDateTime 同源），按时间升序存入环形缓冲。
// - 雷达帧从串口解析（打戳）到 UI 显示结果之间有处理管线延迟（解析 + DSP，
//   通常几十到几百毫秒），而摄像头帧几乎实时。
//   因此 UI 在"处理结果"到达时，用雷达帧的【采集时间戳】去缓冲里找时间上
//   最接近的摄像头帧 —— 匹配发生在采集时刻轴上，管线延迟被天然抵消。
// - 频率失配（摄像头 30fps vs 雷达 ~10fps）由最近邻匹配吸收：最坏偏差是
//   半个摄像头帧周期（~17ms），远小于雷达帧周期。
//
// 线程模型（每个传感器各自一条采集线程，互不抢占）：
//   camera-capture  CameraIngestWorker   帧到达打戳、积压判定、分发（HighPriority）
//   camera-convert  CameraFrameConverter toImage + 原始分辨率 JPEG + 预览缩放（Low）
//   主线程          缓冲入库、最近邻配对、预览上屏
// 采集线程只管"帧什么时候到、要不要收"，转换线程只管像素，主线程只管显示与落盘
// 决策。任何一段卡住都不会让另一段停止收帧。
class CameraSyncController : public QObject
{
    Q_OBJECT

public:
    explicit CameraSyncController(QObject *parent = nullptr);
    ~CameraSyncController() override;

    // 枚举系统摄像头（每次调用重新枚举，支持热插拔后刷新）
    static QStringList cameraNames();

    // 打开指定索引的摄像头（优先 1920x1080@30fps 格式）；失败返回 false 并发 cameraError
    bool start(int deviceIndex);
    // 切换成「外部视频源」模式：不创建 QCamera，由 RealSenseController 通过
    // submitExternalFrame 把 RGB 帧送进来。转换线程、缓冲、最近邻匹配、
    // recordFrameReady 全部与摄像头模式共用，采集落盘格式完全一致。
    bool startExternal(const QString &formatText);
    // 外部源实际生效的档位可能晚于 startExternal 才知道（RealSense 会按 USB
    // 链路自动降速），确认后回填，状态栏与日志才是真的。
    void setExternalFormat(const QString &formatText) { activeFormatText_ = formatText; }
    // 外部源每帧调用一次（主线程）。tsMs 必须是墙钟毫秒，且已与雷达帧同源。
    void submitExternalFrame(qint64 tsMs, const QImage &image);
    // 外部源直接给压缩字节流（RealSense MJPEG 模式）。省掉一次 921 KB 的
    // QImage 跨线程拷贝，也省掉转换线程的 q90 重编码。
    void submitExternalJpegFrame(qint64 tsMs, const QByteArray &jpeg);
    bool externalMode() const { return externalMode_; }
    void stop();
    bool isRunning() const;

    // 录制开关：只有录制期间才让转换线程编码原始分辨率 JPEG（视频合成用）
    void setRecordMode(bool on);

    // 取与 tsMs（墙钟毫秒）最接近的缓冲帧；offsetMsOut 返回 (帧时间 - tsMs)。
    // jpegOut/jpegSizeOut（可选）返回该帧的原始分辨率 JPEG 及尺寸（录制用）。
    //
    // 最近邻有一个物理上限：摄像头按固定帧率出图，任意时刻到最近一帧的距离
    // 不可能超过半个帧周期（30fps → 16.7 ms）。超出说明"这个雷达帧的时刻
    // 根本没有对应的视频帧"（比如首帧早于视频的第一帧、相机中途掉帧），
    // 此时返回空图、offsetMsOut=0，让上层如实写"本帧无视频"，而不是硬套一张
    // 差了三四十毫秒的画面。
    QImage frameNearest(qint64 tsMs, qint64 *offsetMsOut = nullptr,
                        QByteArray *jpegOut = nullptr, QSize *jpegSizeOut = nullptr);

    // 缓冲入口：转换线程完成后调这里入库（主线程执行）。
    // 单独暴露成 public 是为了在无摄像头的机器上对匹配/淘汰逻辑做单元测试。
    // jpeg/jpegSize 传空表示该帧无全分辨率副本（storeFrame 测试钩子路径）
    void storeFrame(qint64 tsMs, const QImage &image,
                     const QByteArray &jpeg = QByteArray(),
                     const QSize &jpegSize = QSize());

    // 取最新一帧（雷达停流时的实时回退显示）
    QImage latestFrame(qint64 *tsMsOut = nullptr);

    // 丢掉早于 tsMs 的缓冲帧。开录前调用：缓冲里通常压着开录前几秒的画面，
    // 首帧配对按"最近邻"会取到点击之前的那张（那帧还没有全分辨率 JPEG），
    // 结果就是视频第一帧空缺、或者开头出现一段采集前的画面。
    void pruneBefore(qint64 tsMs);

    // 缓冲里最新一帧的时间戳（无帧返回 0）。
    // 对齐逻辑需要它回答一个问题：「雷达帧之后是否已经有摄像头帧入库」——
    // 没有的话此刻做最近邻匹配只能往前找，会系统性地把视频提前半帧。
    qint64 newestTs() const;

    // 当前缓冲帧数（诊断用）
    int bufferedCount() const;

    // 启动以来累计入库帧数。UI 每秒取一次差值得"相机实际帧率" ——
    // 驱动降帧（低光自动降速、USB 带宽不足）时这个数字会直接掉下来。
    int framesStored() const { return framesStored_; }

    // 启动后实际生效的采集格式描述（诊断/日志用）
    QString activeFormatText() const;

    // 实测帧周期（相邻缓冲帧时间戳差的中位数，ms）。0 表示样本不足。
    // UI 用它把"最近邻最坏偏差 = 半帧周期"这个理论上限显示出来，
    // frameNearest 也用它作为配对是否成立的判据。
    qint64 frameIntervalMs() const;

    // 帧时间戳用的是哪种时钟（诊断/日志用）：设备时间戳（WMF 给的 IMFSample
    // 时刻）优先，拿不到时退回"到达时刻"。后者抖动大得多，对齐精度会退化。
    QString clockText() const;

signals:
    // 每收到一帧入缓冲后发一次
    void frameCaptured(qint64 tsMs);
    void cameraError(const QString &text);
    void cameraInfo(const QString &text);
    // 录制模式下每一帧的原始分辨率 JPEG（相机自身帧率，不看雷达帧）。
    // 视频按这条流落盘才是忠实录像：30fps 的相机就存 30fps，
    // 播放时长与真实时间 1:1，不会因为雷达帧率低而被"抽帧变快"。
    void recordFrameReady(qint64 tsMs, const QByteArray &jpeg, const QSize &size);
    // 内部：主线程 -> 采集线程（RealSense 帧）
    void externalFrameSubmitted(qint64 tsMs, const QImage &image);
    void externalJpegSubmitted(qint64 tsMs, const QByteArray &jpeg);

private slots:
    void onConverted(qint64 tsMs, const QImage &preview,
                     const QByteArray &jpeg, const QSize &imageSize);

private:
    void startConverter();
    void startIngest();
    void stopIngest();
    void pruneLocked();
    qint64 frameIntervalLocked() const;

    QCamera *camera_ = nullptr;
    QMediaCaptureSession *session_ = nullptr;
    QVideoSink *sink_ = nullptr;
    QThread convertThread_;
    CameraFrameConverter *converter_ = nullptr;
    // 采集线程：帧到达打戳 + 积压判定（见 CameraIngestWorker 的说明）
    QThread ingestThread_;
    CameraIngestWorker *ingest_ = nullptr;

    struct Entry
    {
        qint64 tsMs = 0;
        QImage image;        // kStoreWidth 宽的预览（UI 显示）
        QByteArray jpeg;     // 原始分辨率 JPEG（录制合成视频用；空=无）
        QSize jpegSize;
    };
    // 采集线程写、主线程读，统一走 mutex_
    QVector<Entry> buffer_; // 时间升序
    mutable QMutex mutex_;
    int framesStored_ = 0;       // 启动以来累计入库帧数（诊断）
    std::atomic<int> pending_{0}; // 已投递未完成转换的帧数（积压控制）
    std::atomic<qint64> droppedByBacklog_{0}; // 因积压丢弃的帧数
    // 采集线程每隔一阵报一次时钟拟合情况（clockText() 用），主线程只读缓存
    bool clockDevice_ = false;
    int clockDeviceFrames_ = 0;
    int clockArrivalFrames_ = 0;
    double clockRatePpm_ = 0.0;
    QString activeFormatText_;
    // 外部视频源模式（RealSense）：无 QCamera，但仍跑转换线程、仍用同一缓冲
    bool externalMode_ = false;

    // 缓冲上限：按时间（秒）与数量双重限制
    static constexpr qint64 kMaxAgeMs = 5000;
    static constexpr int kMaxFrames = 450;   // 5 s @ 30fps 有余量
    // 入库预览图缩放宽度：显示区域只有几百像素；全分辨率以 JPEG 形式存
    // 每帧约 200KB（5 s 仅 ~30MB），不占大头
    static constexpr int kStoreWidth = 640;
};
