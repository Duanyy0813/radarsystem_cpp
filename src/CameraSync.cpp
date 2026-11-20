#include "CameraSync.h"

#include <QCamera>
#include <QCameraDevice>
#include <QCameraFormat>
#include <QMediaCaptureSession>
#include <QMediaDevices>
#include <QVideoFrame>
#include <QVideoFrameFormat>
#include <QVideoSink>

#include <QDateTime>
#include <QBuffer>
#include <QDebug>
#include <QImage>

#include <algorithm>

// ---------- CameraFrameConverter ----------

void CameraFrameConverter::convert(const QVideoFrame &frame, qint64 tsMs)
{
    process(tsMs, frame.toImage());
}

void CameraFrameConverter::encode(qint64 tsMs, const QImage &image)
{
    process(tsMs, image);
}

void CameraFrameConverter::encodeJpeg(qint64 tsMs, const QByteArray &jpeg)
{
    // MJPEG 透传：字节流已经是录制要的最终形态，这里只解码一次拿预览。
    // 解码 640x480 baseline JPEG 约 1 ms，比原来每帧 q90 重编码（约 5 ms）便宜，
    // 而且省下的 26 MB/s USB 带宽是实打实的。
    if (jpeg.size() < 2) {
        return;
    }
    const QImage img = QImage::fromData(jpeg, "JPG");
    if (img.isNull()) {
        // 解不出来就不能入库：预览为空会让上层判定"本帧无视频"，录像漏写帧。
        qWarning("CameraFrameConverter: MJPEG 解码失败（%lld 字节），该帧丢弃",
                 static_cast<long long>(jpeg.size()));
        return;
    }
    // 非录制状态下不把 jpeg 留在缓冲里（450 帧 × 40 KB 白占内存），
    // 与 RGB8 路径「只有录制才生成 JPEG」的语义保持一致。
    const bool recording = recordMode_.load(std::memory_order_relaxed);
    emitWithPreview(tsMs, img, recording ? jpeg : QByteArray());
}

void CameraFrameConverter::emitWithPreview(qint64 tsMs, const QImage &img,
                                           const QByteArray &jpeg)
{
    // 预览图供 UI 显示。缩放按 kPreviewIntervalMs 节流：界面最快也只用
    // 10 Hz 的画面，30 fps 每帧都做一次 1080p→640 的平滑缩放纯属浪费。
    // 跳过的帧复用上一张，保证上层拿到的始终是非空图。
    const qint64 nowMs = QDateTime::currentMSecsSinceEpoch();
    if (lastPreview_.isNull() || (nowMs - lastPreviewMs_) >= kPreviewIntervalMs) {
        lastPreview_ = (img.width() > 640)
                           ? img.scaledToWidth(640, Qt::SmoothTransformation)
                           : img;
        lastPreviewMs_ = nowMs;
    }
    emit converted(tsMs, lastPreview_, jpeg, img.size());
}

void CameraFrameConverter::process(qint64 tsMs, const QImage &img)
{
    if (img.isNull()) {
        return;
    }
    // 原始分辨率 JPEG：录制合成 MJPEG AVI 时直接使用该字节流，
    // 不经缩放/重编码，视频清晰度与摄像头采集分辨率一致。
    // 非录制状态不再编码（1080p q90 约 5 ms/帧，30fps 下纯属浪费）。
    QByteArray jpeg;
    if (recordMode_.load(std::memory_order_relaxed)) {
        QBuffer buf(&jpeg);
        buf.open(QIODevice::WriteOnly);
        if (!img.save(&buf, "JPG", 90)) {
            jpeg.clear();
        }
    }
    emitWithPreview(tsMs, img, jpeg);
}

// ---------- CameraIngestWorker ----------

CameraIngestWorker::CameraIngestWorker(std::atomic<int> *pending,
                                       std::atomic<qint64> *dropped, QObject *parent)
    : QObject(parent)
    , pending_(pending)
    , dropped_(dropped)
{
}

bool CameraIngestWorker::admit()
{
    // 积压控制：转换线程还在忙就丢帧。宁可少存一帧，也不能让视频
    // 相对打戳时间产生系统性滞后（对齐精度取决于时间戳语义的纯净）。
    if (pending_->load(std::memory_order_relaxed) >= kMaxPending) {
        const qint64 total = dropped_->fetch_add(1, std::memory_order_relaxed) + 1;
        if ((total % 300) == 1) {
            emit info(QStringLiteral("转换积压，已丢帧 %1（正常情况下应为 0；"
                                     "持续增长说明 CPU 跟不上 30fps 转换）")
                          .arg(total));
        }
        return false;
    }
    return true;
}

void CameraIngestWorker::onVideoFrame(const QVideoFrame &frame)
{
    if (!frame.isValid()) {
        return;
    }
    if (!admit()) {
        return;
    }

    // 帧到达即打戳 —— 时间戳必须与雷达帧同源（都是本机墙钟），
    // 匹配才在"采集时刻轴"上成立。
    //
    // 但"到达时刻"本身带着 USB/驱动/调度的一整套抖动（实测 σ≈5 ms、极值近
    // 40 ms），直接用它当采集时刻，最近邻偏差就会突破"半个帧周期"这个理论上限。
    // WMF 后端在 QVideoFrame::startTime() 里给了帧自己的时间戳
    // （IMFSample 的 100ns 时刻），那才是帧被产出的时刻；FrameClock 负责把它
    // 换算到墙钟并吸收相机与系统时钟的速率差。
    const qint64 arrivalMs = QDateTime::currentMSecsSinceEpoch();
    const qint64 tsMs = frameClock_.toWallMs(qint64(frame.startTime()), arrivalMs);
    pending_->fetch_add(1, std::memory_order_relaxed);
    emit frameReady(frame, tsMs); // QVideoFrame 浅拷贝跨线程，开销可忽略

    if (++framesSeen_ % kClockReportEvery == 0) {
        emit clockUpdated(frameClock_.usingDeviceClock(), frameClock_.deviceFrames(),
                          frameClock_.rateErrorPpm(), frameClock_.arrivalFrames());
    }
}

void CameraIngestWorker::onExternalFrame(qint64 tsMs, const QImage &image)
{
    if (image.isNull()) {
        return;
    }
    // RealSense 的帧时间戳由 SDK 直接给成 OS 墙钟，不需要 FrameClock 拟合，
    // 但积压判据与 UVC 完全一样（排队延迟不能进时间轴）。
    if (!admit()) {
        return;
    }
    pending_->fetch_add(1, std::memory_order_relaxed);
    emit imageReady(tsMs, image);
}

void CameraIngestWorker::onExternalJpegFrame(qint64 tsMs, const QByteArray &jpeg)
{
    if (jpeg.isEmpty()) {
        return;
    }
    // 与 imageReady 同一条路，只是搬的是约 40 KB 的压缩流而不是 921 KB 的位图
    if (!admit()) {
        return;
    }
    pending_->fetch_add(1, std::memory_order_relaxed);
    emit jpegReady(tsMs, jpeg);
}

// ---------- CameraSyncController ----------

CameraSyncController::CameraSyncController(QObject *parent)
    : QObject(parent)
{
    qRegisterMetaType<QVideoFrame>("QVideoFrame");
}

CameraSyncController::~CameraSyncController()
{
    disconnect(this, nullptr, nullptr, nullptr);
    stop();
}

QStringList CameraSyncController::cameraNames()
{
    QStringList names;
    const auto inputs = QMediaDevices::videoInputs();
    names.reserve(inputs.size());
    for (const QCameraDevice &device : inputs) {
        names.append(device.description());
    }
    return names;
}

namespace {

// 从设备支持的格式里挑采集格式。目标：1920x1080 @ 30fps。
//
// 帧率权重远高于分辨率：这块预览面板只有几百像素，720p 和 1080p 看不出差别，
// 但 5fps 和 30fps 的差别肉眼立刻能感到"卡、慢半拍"。很多 USB 摄像头在
// 未压缩格式（YUY2/NV12）下只能给到 1080p@5fps，1080p@30 必须走 MJPG ——
// 所以 MJPG 只做轻微罚分（同分辨率同帧率时才让位给原生格式），不能像以前那样
// 一票否决：那会把 30fps 的 MJPG 换成 5fps 的 YUY2，画面反而垮掉。
struct FormatScore
{
    QCameraFormat format;
    double score = -1.0e9;
};

FormatScore pickBestFormat(const QCameraDevice &device)
{
    FormatScore best;
    const auto formats = device.videoFormats();
    for (const QCameraFormat &f : formats) {
        const QSize res = f.resolution();
        const double fps = f.maxFrameRate();
        const double dw = std::abs(res.width() - 1920.0);
        const double dh = std::abs(res.height() - 1080.0);
        const double dfps = std::abs(fps - 30.0);

        double score = 0.0;
        score -= dw * 1.0;            // 每差 1px 宽 -1
        score -= dh * 1.0;            // 每差 1px 高 -1
        score -= dfps * 50.0;         // 帧率权重高于分辨率
        if (f.pixelFormat() == QVideoFrameFormat::Format_Jpeg) {
            score -= 200.0;           // MJPG：toImage 时要软解，同分时让位给原生格式
        }
        if (score > best.score) {
            best.format = f;
            best.score = score;
        }
    }
    return best;
}

} // namespace

bool CameraSyncController::start(int deviceIndex)
{
    if (deviceIndex < 0) {
        emit cameraError(QStringLiteral("摄像头索引无效: %1").arg(deviceIndex));
        return false;
    }

    const auto inputs = QMediaDevices::videoInputs();
    if (deviceIndex >= inputs.size()) {
        emit cameraError(QStringLiteral("摄像头 %1 不存在（共 %2 个）")
                             .arg(deviceIndex)
                             .arg(inputs.size()));
        return false;
    }

    stop();

    const QCameraDevice &device = inputs.at(deviceIndex);

    camera_ = new QCamera(device, this);
    session_ = new QMediaCaptureSession(this);
    sink_ = new QVideoSink(this);

    session_->setCamera(camera_);
    session_->setVideoSink(sink_);

    // ---- 采集格式：优先 1080P@30fps ----
    const FormatScore picked = pickBestFormat(device);
    if (!picked.format.isNull()) {
        camera_->setCameraFormat(picked.format);
        activeFormatText_ = QStringLiteral("%1x%2 @ %3fps (%4)")
                                .arg(picked.format.resolution().width())
                                .arg(picked.format.resolution().height())
                                .arg(picked.format.maxFrameRate())
                                .arg(QVideoFrameFormat::pixelFormatToString(picked.format.pixelFormat()));
        emit cameraInfo(QStringLiteral("采集格式: %1").arg(activeFormatText_));
    } else {
        activeFormatText_ = QStringLiteral("device default");
    }

    startConverter();
    startIngest();

    // 帧回调从相机后端线程排队到采集线程（不是主线程）：这里绑的是
    // sink -> 采集线程，主线程完全不在帧路径上。
    connect(sink_, &QVideoSink::videoFrameChanged,
            ingest_, &CameraIngestWorker::onVideoFrame, Qt::QueuedConnection);
    connect(camera_, &QCamera::errorOccurred, this,
            [this](QCamera::Error, const QString &errorString) {
                emit cameraError(errorString);
            });

    {
        QMutexLocker lock(&mutex_);
        buffer_.clear();
        framesStored_ = 0;
    }
    pending_ = 0;
    droppedByBacklog_ = 0;

    camera_->start();
    return true;
}

void CameraSyncController::startConverter()
{
    converter_ = new CameraFrameConverter();
    converter_->moveToThread(&convertThread_);
    connect(converter_, &CameraFrameConverter::converted,
            this, &CameraSyncController::onConverted, Qt::QueuedConnection);
    connect(&convertThread_, &QThread::finished,
            converter_, &QObject::deleteLater);
    // 图像转换是可丢可慢的辅助工作：优先级压到串口/解析线程之下，
    // 低配机上宁可掉几帧预览，也不能挤占接收与解析的时间片。
    convertThread_.setObjectName(QStringLiteral("camera-convert"));
    convertThread_.start(QThread::LowPriority);
}

void CameraSyncController::startIngest()
{
    if (!ingestThread_.isRunning()) {
        if (!converter_) {
            // 采集线程要直投转换线程，两个线程必须成对存在（start/startExternal
            // 都是先 startConverter 再 startIngest，这里只是防一手）
            return;
        }
        ingest_ = new CameraIngestWorker(&pending_, &droppedByBacklog_);
        ingest_->moveToThread(&ingestThread_);
        // 采集线程只做打戳 + 一次判定 + 投递，工作量微秒级；抬到高优先级是为了
        // 让「帧已在队列里等着处理」这段时间尽量短 —— 时间戳语义要求它不排队。
        connect(&ingestThread_, &QThread::finished, ingest_, &QObject::deleteLater);
        connect(ingest_, &CameraIngestWorker::frameReady,
                converter_, &CameraFrameConverter::convert, Qt::QueuedConnection);
        connect(ingest_, &CameraIngestWorker::imageReady,
                converter_, &CameraFrameConverter::encode, Qt::QueuedConnection);
        connect(ingest_, &CameraIngestWorker::jpegReady,
                converter_, &CameraFrameConverter::encodeJpeg, Qt::QueuedConnection);
        connect(ingest_, &CameraIngestWorker::info, this, &CameraSyncController::cameraInfo);
        connect(ingest_, &CameraIngestWorker::clockUpdated, this,
                [this](bool deviceClock, int deviceFrames, double ppm, int arrivalFrames) {
                    clockDevice_ = deviceClock;
                    clockDeviceFrames_ = deviceFrames;
                    clockRatePpm_ = ppm;
                    clockArrivalFrames_ = arrivalFrames;
                }, Qt::QueuedConnection);
        // 主线程 -> 采集线程（RealSense 等外部源）
        connect(this, &CameraSyncController::externalFrameSubmitted,
                ingest_, &CameraIngestWorker::onExternalFrame, Qt::QueuedConnection);
        connect(this, &CameraSyncController::externalJpegSubmitted,
                ingest_, &CameraIngestWorker::onExternalJpegFrame, Qt::QueuedConnection);
        ingestThread_.setObjectName(QStringLiteral("camera-capture"));
        ingestThread_.start(QThread::HighPriority);
    }
    // 重置帧时钟（在采集线程里做：它属于那个线程的状态，主线程不直接碰）
    QMetaObject::invokeMethod(ingest_, [w = ingest_]() { w->resetClock(); },
                              Qt::QueuedConnection);
}

void CameraSyncController::stopIngest()
{
    if (ingestThread_.isRunning()) {
        ingestThread_.quit();
        // 有界等待：正常一个事件循环就退出。超时说明线程还活着，不能把
        // ingest_ 置空后继续用同一个 QThread 重启（旧线程仍在投帧）；
        // 只在关闭路径强制终止，保证后续 start/析构不会撞上运行中的线程。
        if (!ingestThread_.wait(1200)) {
            emit cameraError(QStringLiteral("相机采集线程未及时退出，已强制终止"));
            ingestThread_.terminate();
            ingestThread_.wait(500);
        }
    }
    ingest_ = nullptr; // 由 QThread::finished 的 deleteLater 回收
}

bool CameraSyncController::startExternal(const QString &formatText)
{
    stop();
    externalMode_ = true;
    activeFormatText_ = formatText;
    startConverter();
    startIngest();
    {
        QMutexLocker lock(&mutex_);
        buffer_.clear();
        framesStored_ = 0;
    }
    pending_ = 0;
    droppedByBacklog_ = 0;
    return true;
}

void CameraSyncController::submitExternalFrame(qint64 tsMs, const QImage &image)
{
    if (!externalMode_ || image.isNull() || !ingest_) {
        return;
    }
    // 投到采集线程去做积压判定与打戳派发，与 UVC 帧走同一条路。
    emit externalFrameSubmitted(tsMs, image);
}

void CameraSyncController::submitExternalJpegFrame(qint64 tsMs, const QByteArray &jpeg)
{
    if (!externalMode_ || jpeg.isEmpty() || !ingest_) {
        return;
    }
    emit externalJpegSubmitted(tsMs, jpeg);
}

void CameraSyncController::stop()
{
    if (camera_) {
        camera_->stop();
    }
    if (session_) {
        session_->setVideoSink(nullptr);
        session_->setCamera(nullptr);
    }
    // 先停采集（不再有帧投递），再停转换线程，避免还有未完成的投递
    stopIngest();
    if (convertThread_.isRunning()) {
        convertThread_.quit();
        // 同上：转换线程只做 JPEG 解码/缩放，没有硬件等待，1.2 s 足够收尾；
        // 超时则强制终止，避免下一次 start 复用仍在运行的 QThread。
        if (!convertThread_.wait(1200)) {
            convertThread_.terminate();
            convertThread_.wait(500);
        }
    }
    delete sink_;
    sink_ = nullptr;
    delete session_;
    session_ = nullptr;
    delete camera_;
    camera_ = nullptr;
    converter_ = nullptr; // 由 QThread::finished 的 deleteLater 回收
    activeFormatText_.clear();
    externalMode_ = false;
}

bool CameraSyncController::isRunning() const
{
    // 外部源没有 QCamera 可问；startExternal 成功即视为运行中（stop 会清标志）
    return externalMode_ || (camera_ != nullptr && camera_->isActive());
}

void CameraSyncController::setRecordMode(bool on)
{
    if (converter_) {
        converter_->setRecordMode(on);
    }
}

void CameraSyncController::onConverted(qint64 tsMs, const QImage &preview,
                                      const QByteArray &jpeg, const QSize &imageSize)
{
    pending_.fetch_sub(1, std::memory_order_relaxed);
    // 先发录像流，再入库：
    //   storeFrame 会立刻发 frameCaptured，进而驱动对齐队列把雷达帧投给写线程；
    //   如果录像帧晚一步发，写线程可能先收到雷达帧、再收到它引用的视频帧，
    //   camFrameIdx 就会查不到（csv 里视频帧号为空）。顺序反过来就没有这个缝。
    // 录制期每一帧都给录像一份：视频按相机自己的帧率落盘（30fps 相机 = 30fps
    // 视频），而不是"每个雷达帧抽一张"。抽帧会让 5 秒的采集只写出 ~15.8fps，
    // 播放器按 30fps 播就变成 2.6 秒的快放，动作自然出现在错误的时刻。
    if (!jpeg.isEmpty()) {
        emit recordFrameReady(tsMs, jpeg, imageSize);
    }
    storeFrame(tsMs, preview, jpeg, imageSize);
}

void CameraSyncController::storeFrame(qint64 tsMs, const QImage &image,
                                      const QByteArray &jpeg,
                                      const QSize &jpegSize)
{
    if (image.isNull()) {
        return;
    }
    QMutexLocker lock(&mutex_);
    buffer_.append({tsMs, image, jpeg, jpegSize});
    ++framesStored_;
    pruneLocked();
    lock.unlock();
    emit frameCaptured(tsMs);
}

void CameraSyncController::pruneLocked()
{
    // 数量上限
    while (buffer_.size() > kMaxFrames) {
        buffer_.removeFirst();
    }
    // 时间上限：只保留最近 kMaxAgeMs
    const qint64 cutoff = QDateTime::currentMSecsSinceEpoch() - kMaxAgeMs;
    int drop = 0;
    while (drop < buffer_.size() && buffer_.at(drop).tsMs < cutoff) {
        ++drop;
    }
    if (drop > 0) {
        buffer_.remove(0, drop);
    }
}

QImage CameraSyncController::frameNearest(qint64 tsMs, qint64 *offsetMsOut,
                                         QByteArray *jpegOut, QSize *jpegSizeOut)
{
    QMutexLocker lock(&mutex_);
    if (buffer_.isEmpty()) {
        if (offsetMsOut) {
            *offsetMsOut = 0;
        }
        if (jpegOut) {
            jpegOut->clear();
        }
        if (jpegSizeOut) {
            *jpegSizeOut = QSize();
        }
        return QImage();
    }

    // 缓冲按时间升序，二分找最近邻
    int lo = 0;
    int hi = buffer_.size() - 1;
    while (lo < hi) {
        const int mid = (lo + hi) / 2;
        if (buffer_.at(mid).tsMs < tsMs) {
            lo = mid + 1;
        } else {
            hi = mid;
        }
    }

    // lo 是第一个 >= tsMs 的位置；lo-1 是最后一个 < tsMs 的位置，二者取近
    int best = lo;
    if (lo > 0
        && qAbs(buffer_.at(lo).tsMs - tsMs) > qAbs(buffer_.at(lo - 1).tsMs - tsMs)) {
        best = lo - 1;
    }

    // 最近邻的物理上限：摄像头按固定帧率出图，任意时刻到最近一帧的距离不会
    // 超过半个帧周期（30fps → 16.7 ms）。超出就说明这段时刻压根没有画面
    // （首帧早于视频第一帧、相机中途掉帧、缓冲被裁掉），如实返回"无匹配"，
    // 而不是硬套一张差了三四十毫秒的图 —— 那正是此前 csv 里首帧 +49 ms 的来源。
    const qint64 interval = frameIntervalLocked();
    if (interval > 0 && qAbs(buffer_.at(best).tsMs - tsMs) > qMax<qint64>(10, interval / 2)) {
        if (offsetMsOut) {
            *offsetMsOut = 0;
        }
        if (jpegOut) {
            jpegOut->clear();
        }
        if (jpegSizeOut) {
            *jpegSizeOut = QSize();
        }
        return QImage();
    }

    if (offsetMsOut) {
        *offsetMsOut = buffer_.at(best).tsMs - tsMs;
    }
    if (jpegOut) {
        *jpegOut = buffer_.at(best).jpeg;
    }
    if (jpegSizeOut) {
        *jpegSizeOut = buffer_.at(best).jpegSize;
    }
    return buffer_.at(best).image;
}

qint64 CameraSyncController::frameIntervalLocked() const
{
    const int n = int(buffer_.size());
    if (n < 4) {
        return 0; // 样本太少，中位数不可信，先不做判据
    }
    const int take = qMin(n - 1, 30);
    QVector<qint64> gaps;
    gaps.reserve(take);
    for (int i = n - take; i < n; ++i) {
        const qint64 gap = buffer_.at(i).tsMs - buffer_.at(i - 1).tsMs;
        if (gap > 0) {
            gaps.append(gap);
        }
    }
    if (gaps.size() < 3) {
        return 0;
    }
    // 取中位数而不是均值：偶发的一两帧掉帧（间隔翻倍）不该把上限放大
    std::sort(gaps.begin(), gaps.end());
    return gaps.at(gaps.size() / 2);
}

qint64 CameraSyncController::frameIntervalMs() const
{
    QMutexLocker lock(&mutex_);
    return frameIntervalLocked();
}

QString CameraSyncController::clockText() const
{
    if (externalMode_) {
        // RealSense 的帧时间戳由 SDK 直接给成 OS 墙钟（SYSTEM_TIME / GLOBAL_TIME），
        // 与雷达帧的 QDateTime 同源，不需要 FrameClock 拟合设备时钟。
        return QStringLiteral("RealSense 帧时间戳（墙钟，实测帧周期 %1 ms）")
            .arg(frameIntervalMs());
    }
    // 时钟拟合统计由采集线程周期性上报，这里只读缓存（clockText 每秒被状态栏
    // 调一次，不能为了一个诊断字符串去跨线程等采集线程）
    if (clockDevice_) {
        return QStringLiteral("设备时间戳（%1 帧，速率差 %2 ppm）")
            .arg(clockDeviceFrames_)
            .arg(clockRatePpm_, 0, 'f', 0);
    }
    return QStringLiteral("到达时刻（后端未给设备时间戳，%1 帧）")
        .arg(clockArrivalFrames_);
}

QImage CameraSyncController::latestFrame(qint64 *tsMsOut)
{
    QMutexLocker lock(&mutex_);
    if (buffer_.isEmpty()) {
        return QImage();
    }
    const Entry &entry = buffer_.constLast();
    if (tsMsOut) {
        *tsMsOut = entry.tsMs;
    }
    return entry.image;
}

qint64 CameraSyncController::newestTs() const
{
    QMutexLocker lock(&mutex_);
    return buffer_.isEmpty() ? 0 : buffer_.constLast().tsMs;
}

void CameraSyncController::pruneBefore(qint64 tsMs)
{
    if (tsMs <= 0) {
        return;
    }
    QMutexLocker lock(&mutex_);
    // 缓冲按时间升序，从头删到第一条 >= tsMs 的位置
    int drop = 0;
    while (drop < buffer_.size() && buffer_.at(drop).tsMs < tsMs) {
        ++drop;
    }
    if (drop > 0) {
        buffer_.remove(0, drop);
    }
}

int CameraSyncController::bufferedCount() const
{
    QMutexLocker lock(&mutex_);
    return buffer_.size();
}

QString CameraSyncController::activeFormatText() const
{
    return activeFormatText_;
}
