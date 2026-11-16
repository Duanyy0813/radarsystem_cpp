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
                             bool saveRaw)
{
    dirPath_ = dirPath;
    params_ = params;
    saveRaw_ = saveRaw;
    frames_ = 0;
    bytes_ = 0;
    sinceFlush_ = 0;
    startedAtMs_ = QDateTime::currentMSecsSinceEpoch();

    QDir dir(dirPath_);
    if (!dir.mkpath(QStringLiteral("."))) {
        emit ioError(QStringLiteral("建目录失败：%1").arg(dirPath_));
        return false;
    }

    csv_.setFileName(dir.filePath(QStringLiteral("iwr6843_frames.csv")));
    if (!csv_.open(QIODevice::WriteOnly | QIODevice::Text | QIODevice::Truncate)) {
        emit ioError(QStringLiteral("打不开 iwr6843_frames.csv：%1").arg(csv_.errorString()));
        return false;
    }
    QTextStream out(&csv_);
    out << "frameIdx,tsMs,byteOffset,bytes,dcaPackets\n";
    out.flush();

    if (saveRaw_) {
        raw_.setFileName(dir.filePath(QStringLiteral("iwr6843_adc.bin")));
        if (!raw_.open(QIODevice::WriteOnly | QIODevice::Truncate)) {
            emit ioError(QStringLiteral("打不开 iwr6843_adc.bin：%1").arg(raw_.errorString()));
            csv_.close();
            return false;
        }
    }
    return true;
}

void Iwr6843Writer::writeFrame(const QByteArray &frame, qint64 tsMs, int packetsInFrame)
{
    if (!csv_.isOpen()) {
        return;
    }
    const qint64 offset = bytes_;
    if (saveRaw_ && raw_.isOpen()) {
        const qint64 w = raw_.write(frame);
        if (w != frame.size()) {
            emit ioError(QStringLiteral("写 iwr6843_adc.bin 失败：%1").arg(raw_.errorString()));
        }
    }
    {
        QTextStream out(&csv_);
        out << frames_ << ',' << tsMs << ',' << offset << ',' << frame.size() << ','
            << packetsInFrame << '\n';
    }
    ++frames_;
    if (frames_ == 1) {
        firstTsMs_ = tsMs;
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
        "iwr6843_adc.bin 每帧 %1 字节；每复采样点 4 B（I/Q int16 小端），"
        "8 B 一组 = I0 I1 Q0 Q1；样本排列 chirp -> RX -> sample；"
        "做距离谱时虚部需取反（硬件 Q 符号相反）")
                           .arg(params_.frameBytes());

    QFile metaFile(QDir(dirPath_).filePath(QStringLiteral("metadata.json")));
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
    if (recording_) {
        if (error) {
            *error = QStringLiteral("已经在采集中");
        }
        return false;
    }
    const QDir base(AppPaths::rootDir() + QStringLiteral("/captures"));
    const QString dir = base.filePath(QStringLiteral("iwr6843_%1").arg(stamp()));

    bool ok = false;
    // 目录创建与开文件都在写线程里做，避免主线程被慢盘卡住；
    // 这里用阻塞连接拿结果，失败要能立刻告诉用户
    QMetaObject::invokeMethod(
        writer_,
        [&]() { ok = writer_->openFiles(dir, params, saveRaw); },
        Qt::BlockingQueuedConnection);
    if (!ok) {
        if (error) {
            *error = QStringLiteral("创建采集目录失败：%1").arg(dir);
        }
        return false;
    }
    dirPath_ = dir;
    framesSaved_ = 0;
    bytesSaved_ = 0;
    recording_ = true;
    return true;
}

void Iwr6843Recorder::saveFrame(const QByteArray &frame, qint64 tsMs, int packetsInFrame)
{
    if (!recording_) {
        return;
    }
    emit writeFrameRequested(frame, tsMs, packetsInFrame);
}

void Iwr6843Recorder::finish(const QJsonObject &meta)
{
    if (!recording_) {
        return;
    }
    recording_ = false;
    emit closeRequested(meta);
}
