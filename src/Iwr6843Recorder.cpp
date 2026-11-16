#include "Iwr6843Recorder.h"

#include <QDateTime>
#include <QDir>
#include <QTextStream>

#include "AppPaths.h"

namespace
{
QString stamp()
{
    return QDateTime::currentDateTime().toString(QStringLiteral("yyyyMMdd_HHmmss"));
}
} // namespace

// ---------------------------------------------------------------------------
// 写线程
// ---------------------------------------------------------------------------
bool Iwr6843Writer::openFiles(const QString &dirPath, const Iwr6843Params &params,
                             bool saveRaw, qint64 sessionStartMs)
{
    dirPath_ = dirPath;
    params_ = params;
    saveRaw_ = saveRaw;
    sessionStartMs_ = sessionStartMs;
    frames_ = 0;
    bytes_ = 0;
    gapFrames_ = 0;
    sinceFlush_ = 0;
    startedAtMs_ = QDateTime::currentMSecsSinceEpoch();

    QDir dir(dirPath_);
    if (!dir.mkpath(QStringLiteral("."))) {
        emit ioError(QStringLiteral("建目录失败：%1").arg(dirPath_));
        return false;
    }

    // 独立落盘也只留数据文件 ti.bin：不再写 ti_timestamps.csv / ti_metadata.json。
    // 帧号 = 文件里的帧序（定长帧，第 i 帧从 i*frameBytes 开始），无需单独时间戳表。
    if (saveRaw_) {
        raw_.setFileName(dir.filePath(QStringLiteral("ti.bin")));
        if (!raw_.open(QIODevice::WriteOnly | QIODevice::Truncate)) {
            emit ioError(QStringLiteral("打不开 ti.bin：%1").arg(raw_.errorString()));
            csv_.close();
            return false;
        }
    }
    return true;
}

void Iwr6843Writer::writeFrame(const QByteArray &frame, qint64 tsMs, int packetsInFrame,
                              bool gapFilled)
{
    Q_UNUSED(packetsInFrame);
    if (!saveRaw_ || !raw_.isOpen()) {
        return;
    }
    const qint64 w = raw_.write(frame);
    if (w != frame.size()) {
        emit ioError(QStringLiteral("写 ti.bin 失败：%1").arg(raw_.errorString()));
    }
    // gapFilled=1 的坏帧仍写入以保持帧号连续（离线处理按 RD 侧剔除）。
    ++frames_;
    if (frames_ == 1) {
        firstTsMs_ = tsMs;
    }
    if (gapFilled) {
        ++gapFrames_;
    }
    lastTsMs_ = tsMs;
    bytes_ += frame.size();
    sinceFlush_ += frame.size();
    if (sinceFlush_ >= 4 * 1024 * 1024) {
        raw_.flush();
        sinceFlush_ = 0;
    }
    emit frameWritten(frames_, bytes_);
}

void Iwr6843Writer::closeFiles(const QJsonObject &meta)
{
    Q_UNUSED(meta);
    if (raw_.isOpen()) {
        raw_.flush();
        raw_.close();
    }
    if (dirPath_.isEmpty()) {
        return;
    }
    // 帧率/丢包仍写进日志（exe 目录），采集目录里只有 ti.bin 一个数据文件。
    const qint64 spanMs = (frames_ > 1) ? (lastTsMs_ - firstTsMs_) : 0;
    qInfo().noquote() << QStringLiteral("[IWR6843] 独立落盘收尾：目录=%1 %2帧/%3B "
                                        "每帧%4B 补零坏帧%5 实测%6fps")
                             .arg(dirPath_)
                             .arg(frames_)
                             .arg(bytes_)
                             .arg(params_.frameBytes())
                             .arg(gapFrames_)
                             .arg(spanMs > 0 ? double(frames_ - 1) * 1000.0 / spanMs : 0.0,
                                  0, 'f', 2);
    emit closed(dirPath_, frames_, bytes_);
    dirPath_.clear();
}

// ---------------------------------------------------------------------------
// 门面
// ---------------------------------------------------------------------------
Iwr6843Recorder::Iwr6843Recorder(QObject *parent)
    : QObject(parent)
{
    writer_ = new Iwr6843Writer();
    writer_->moveToThread(&thread_);
    connect(&thread_, &QThread::finished, writer_, &QObject::deleteLater);
    connect(this, &Iwr6843Recorder::writeFrameRequested, writer_,
            &Iwr6843Writer::writeFrame, Qt::QueuedConnection);
    connect(this, &Iwr6843Recorder::closeRequested, writer_, &Iwr6843Writer::closeFiles,
            Qt::QueuedConnection);
    connect(writer_, &Iwr6843Writer::frameWritten, this,
            [this](int frames, qint64 bytes) {
                framesSaved_ = frames;
                bytesSaved_ = bytes;
                emit progress(frames, bytes);
            },
            Qt::QueuedConnection);
    connect(writer_, &Iwr6843Writer::closed, this,
            [this](const QString &dir, int frames, qint64 bytes) {
                recording_ = false;
                emit finished(dir, frames, bytes);
            },
            Qt::QueuedConnection);
    connect(writer_, &Iwr6843Writer::ioError, this, &Iwr6843Recorder::errorOccurred,
            Qt::QueuedConnection);
    thread_.setObjectName(QStringLiteral("iwr6843-writer"));
    thread_.start();
}

Iwr6843Recorder::~Iwr6843Recorder()
{
    if (recording_) {
        finish(QJsonObject());
    }
    thread_.quit();
    thread_.wait(3000);
}

bool Iwr6843Recorder::start(const Iwr6843Params &params, bool saveRaw, QString *error)
{
    const QDir base(AppPaths::rootDir() + QStringLiteral("/captures"));
    const QString dir = base.filePath(QStringLiteral("iwr6843_%1").arg(stamp()));
    return startIn(dir, 0, params, saveRaw, error);
}

bool Iwr6843Recorder::startSession(const QString &dirPath, qint64 sessionStartMs,
                                   QString *error)
{
    if (recording_) {
        if (error) {
            *error = QStringLiteral("已经在采集中");
        }
        return false;
    }
    if (!sessionSink_) {
        if (error) {
            *error = QStringLiteral("未接上会话落盘通道");
        }
        return false;
    }
    Q_UNUSED(sessionStartMs);
    // 会话模式下本类不建任何文件：ti.bin 由会话写线程在对齐后统一写，
    // 会话时钟由写线程按四路共同时基统一处理，这里只负责把帧递过去。
    dirPath_ = dirPath;
    sessionFrames_.store(0, std::memory_order_relaxed);
    sessionBytes_.store(0, std::memory_order_relaxed);
    framesSaved_ = 0;
    bytesSaved_ = 0;
    recording_ = true;
    return true;
}

bool Iwr6843Recorder::startIn(const QString &dirPath, qint64 sessionStartMs,
                              const Iwr6843Params &params, bool saveRaw, QString *error)
{
    if (recording_) {
        if (error) {
            *error = QStringLiteral("已经在采集中");
        }
        return false;
    }

    bool ok = false;
    // 目录创建与开文件都在写线程里做，避免主线程被慢盘卡住；
    // 这里用阻塞连接拿结果，失败要能立刻告诉用户
    QMetaObject::invokeMethod(
        writer_,
        [&]() { ok = writer_->openFiles(dirPath, params, saveRaw, sessionStartMs); },
        Qt::BlockingQueuedConnection);
    if (!ok) {
        if (error) {
            *error = QStringLiteral("创建采集目录失败：%1").arg(dirPath);
        }
        return false;
    }
    dirPath_ = dirPath;
    framesSaved_ = 0;
    bytesSaved_ = 0;
    recording_ = true;
    return true;
}

void Iwr6843Recorder::saveFrame(const QByteArray &frame, qint64 tsMs, int packetsInFrame,
                                bool gapFilled)
{
    if (!recording_) {
        return;
    }
    if (sessionSink_) {
        // 会话模式：直接交给会话写线程去和另外三路配对。这一句跑在 UDP
        // 收包线程里，所以 sink 只做一次投递，不做任何 IO。
        sessionFrames_.fetch_add(1, std::memory_order_relaxed);
        sessionBytes_.fetch_add(frame.size(), std::memory_order_relaxed);
        sessionSink_(frame, tsMs, packetsInFrame, gapFilled);
        return;
    }
    emit writeFrameRequested(frame, tsMs, packetsInFrame, gapFilled);
}

void Iwr6843Recorder::finish(const QJsonObject &meta)
{
    if (!recording_) {
        return;
    }
    recording_ = false;
    if (sessionSink_) {
        // 会话模式：文件由会话写线程持有，它会在自己的收尾里把剩余对齐单元
        // 写完再关 ti.bin。这里回报的是「收到了多少帧」，不是「写成多少帧」——
        // 会话模式下本类不持有文件，帧数由会话写线程统计。
        emit finished(dirPath_, sessionFrames_.load(std::memory_order_relaxed),
                      sessionBytes_.load(std::memory_order_relaxed));
        return;
    }
    emit closeRequested(meta);
}
