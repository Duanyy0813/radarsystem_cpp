#include "Iwr6843Recorder.h"

#include <QDateTime>
#include <QDir>
#include <QJsonDocument>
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
                             bool saveRaw, qint64 sessionStartMs,
                             SessionSyncCollector *sync)
{
    dirPath_ = dirPath;
    params_ = params;
    saveRaw_ = saveRaw;
    sessionStartMs_ = sessionStartMs;
    sync_ = sync;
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

    // 帧号 = ti.bin 里的帧序（0 起、连续），offsetMs = tsMs - t0（四路共同时基）。
    // byteOffset 是该帧在 bin 里的起始字节，用来「按第 i 行直接定位第 i 帧」。
    csv_.setFileName(dir.filePath(QStringLiteral("ti_timestamps.csv")));
    if (!csv_.open(QIODevice::WriteOnly | QIODevice::Text | QIODevice::Truncate)) {
        emit ioError(QStringLiteral("打不开 ti_timestamps.csv：%1").arg(csv_.errorString()));
        return false;
    }
    QTextStream out(&csv_);
    out << "frameIdx,tsMs,offsetMs,byteOffset,bytes,dcaPackets,gapFilled\n";
    out.flush();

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
    if (!csv_.isOpen()) {
        return;
    }
    const qint64 offset = bytes_;
    if (saveRaw_ && raw_.isOpen()) {
        const qint64 w = raw_.write(frame);
        if (w != frame.size()) {
            emit ioError(QStringLiteral("写 ti.bin 失败：%1").arg(raw_.errorString()));
        }
    }
    {
        // gapFilled=1：这一帧组装时补过零（UDP 丢包被填平），字节位置仍然对齐，
        // 但相位已经不连续，离线处理时要跳过它（RD 那边就是这么做的）
        QTextStream out(&csv_);
        out << frames_ << ',' << tsMs << ','
            << (sessionStartMs_ > 0 ? tsMs - sessionStartMs_ : 0) << ',' << offset << ','
            << frame.size() << ',' << packetsInFrame << ',' << (gapFilled ? 1 : 0) << '\n';
    }
    if (sync_) {
        sync_->note(SessionSyncCollector::Ti, frames_, tsMs);
    }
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
        if (raw_.isOpen()) {
            raw_.flush();
        }
        csv_.flush();
        sinceFlush_ = 0;
    }
    emit frameWritten(frames_, bytes_);
}

void Iwr6843Writer::closeFiles(const QJsonObject &meta)
{
    if (raw_.isOpen()) {
        raw_.flush();
        raw_.close();
    }
    if (csv_.isOpen()) {
        csv_.flush();
        csv_.close();
    }
    if (dirPath_.isEmpty()) {
        return;
    }

    QJsonObject m = meta;
    m["frames"] = frames_;
    m["adcBytes"] = double(bytes_);
    m["frameBytes"] = double(params_.frameBytes());
    m["gapFilledFrames"] = gapFrames_;
    m["firstTsMs"] = double(firstTsMs_);
    m["lastTsMs"] = double(lastTsMs_);
    if (sessionStartMs_ > 0) {
        m["sessionStartMs"] = double(sessionStartMs_);
        m["firstOffsetMs"] = double(firstTsMs_ - sessionStartMs_);
        m["lastOffsetMs"] = double(lastTsMs_ - sessionStartMs_);
    }
    // durationSec / measuredFps 按首末帧时间戳算：中间夹着对齐、收尾（RECORD_STOP）
    // 的耗时，用「开录→关文件」会把帧率算低（实测 20 fps 的流报成 17.7）
    const qint64 spanMs = (frames_ > 1) ? (lastTsMs_ - firstTsMs_) : 0;
    m["durationSec"] = double(spanMs) / 1000.0;
    m["wallSec"] = double(QDateTime::currentMSecsSinceEpoch() - startedAtMs_) / 1000.0;
    m["savedAt"] = QDateTime::currentDateTime().toString(Qt::ISODate);
    if (frames_ > 1 && spanMs > 0) {
        m["measuredFps"] = double(frames_ - 1) * 1000.0 / double(spanMs);
    }
    m["rawLayout"] = QStringLiteral(
        "ti.bin 每帧 %1 字节；每复采样点 4 B（I/Q int16 小端），"
        "8 B 一组 = I0 I1 Q0 Q1；样本排列 chirp -> RX -> sample；"
        "做距离谱时虚部需取反（硬件 Q 符号相反）。"
        "ti_timestamps.csv 的 offsetMs = tsMs - session.json 的 t0Ms，"
        "gapFilled=1 的行是丢包补零的坏帧，离线处理请跳过")
                           .arg(params_.frameBytes());

    QFile metaFile(QDir(dirPath_).filePath(QStringLiteral("ti_metadata.json")));
    if (metaFile.open(QIODevice::WriteOnly | QIODevice::Truncate)) {
        metaFile.write(QJsonDocument(m).toJson(QJsonDocument::Indented));
        metaFile.close();
    }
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
        [&]() {
            ok = writer_->openFiles(dirPath, params, saveRaw, sessionStartMs, syncCollector_);
        },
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
    emit writeFrameRequested(frame, tsMs, packetsInFrame, gapFilled);
}

void Iwr6843Recorder::finish(const QJsonObject &meta)
{
    if (!recording_) {
        return;
    }
    recording_ = false;
    emit closeRequested(meta);
}
