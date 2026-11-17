#include "CaptureReplay.h"

#include "IrCameraController.h"

#include <QDir>
#include <QFile>
#include <QTextStream>
#include <QDateTime>

#include <algorithm>
#include <cstring>
#include <functional>
#include <vector>

namespace {

// CSV 第一行可能带 UTF-8 BOM
QString cleanHeader(QString s)
{
    if (s.startsWith(QChar(0xFEFF))) {
        s.remove(0, 1);
    }
    return s.trimmed();
}

int columnIndex(const QVector<QString> &header, const QString &name)
{
    return header.indexOf(name);
}

QString cell(const QStringList &row, int col)
{
    return (col >= 0 && col < row.size()) ? row.at(col).trimmed() : QString();
}

// 近蓝远红，和 RealSense 实时预览同一套观感
QRgb depthColor(double t)
{
    t = std::clamp(t, 0.0, 1.0);
    int r = 0, g = 0, b = 0;
    if (t < 0.25) {
        b = 255;
        g = int(255.0 * t / 0.25);
    } else if (t < 0.5) {
        g = 255;
        b = int(255.0 * (0.5 - t) / 0.25);
    } else if (t < 0.75) {
        r = int(255.0 * (t - 0.5) / 0.25);
        g = 255;
    } else {
        r = 255;
        g = int(255.0 * (1.0 - t) / 0.25);
    }
    return qRgb(r, g, b);
}

} // namespace

CaptureReplay::CaptureReplay(QObject *parent) : QObject(parent)
{
    timer_.setObjectName(QStringLiteral("capture-replay"));
    baseMs_ = QDateTime::currentMSecsSinceEpoch();
    wallClock_.start();
    connect(&timer_, &QTimer::timeout, this, &CaptureReplay::tick);
}

CaptureReplay::~CaptureReplay()
{
    stop();
}

bool CaptureReplay::load(const QString &dirPath, QString *error)
{
    stop();
    summary_ = Summary();
    offsetsMs_.clear();
    aviOffsets_.clear();
    aviSizes_.clear();
    resetCounters();

    const QDir dir(dirPath);
    if (!dir.exists()) {
        if (error) {
            *error = QStringLiteral("目录不存在：%1").arg(dirPath);
        }
        return false;
    }
    summary_.dir = dir.absolutePath();

    // 各路文件按优先级找（兼容早期命名）
    struct FileSpec
    {
        Channel *channel;
        const char *name;
        const char *legacy;
    };
    const FileSpec specs[] = {
        {&summary_.huawei,   "huawei.dat",    "raw_serial.dat"},
        {&summary_.ti,       "ti.bin",        "iwr6843_adc.bin"},
        {&summary_.video,    "video.avi",     "camera.avi"},
        {&summary_.depth,    "depth.raw",     "depth_u16.raw"},
        {&summary_.infrared, "infrared.raw",  nullptr},
    };
    for (const FileSpec &spec : specs) {
        QString path = dir.filePath(QString::fromLatin1(spec.name));
        if (!QFile::exists(path) && spec.legacy) {
            path = dir.filePath(QString::fromLatin1(spec.legacy));
        }
        if (QFile::exists(path)) {
            spec.channel->enabled = true;
            spec.channel->file = path;
        }
    }

    if (!readSync(error)) {
        return false;
    }

    // 逐路核对定长帧，不对的通道直接停用（日志里会给原因），不让坏数据污染显示
    const qint64 n = summary_.frames;
    auto checkFixed = [&](Channel &ch, qint64 expected, const char *name) -> bool {
        if (!ch.enabled) {
            return false;
        }
        QFile f(ch.file);
        if (!f.open(QIODevice::ReadOnly)) {
            ch.enabled = false;
            summary_.notes << QStringLiteral("%1: 文件打不开").arg(QLatin1String(name));
            return false;
        }
        const qint64 bytes = f.size();
        f.close();
        if (expected > 0) {
            if (bytes != n * expected) {
                ch.enabled = false;
                summary_.notes << QStringLiteral("%1: 文件 %2 B ≠ 帧数 %3 × 每帧 %4")
                                   .arg(QLatin1String(name)).arg(bytes).arg(n).arg(expected);
                return false;
            }
            ch.frameBytes = expected;
        } else {
            if (bytes <= 0 || bytes % n != 0) {
                ch.enabled = false;
                summary_.notes << QStringLiteral("%1: 文件 %2 B 不能按 %3 帧整除")
                                   .arg(QLatin1String(name)).arg(bytes).arg(n);
                return false;
            }
            ch.frameBytes = bytes / n;
        }
        return true;
    };

    // 视频先索引，拿到宽高才能核对 depth.raw 的帧长
    if (summary_.video.enabled && !indexAvi(error)) {
        summary_.video.enabled = false;
        summary_.notes << QStringLiteral("video: AVI 索引失败：%1")
                           .arg(error ? *error : QStringLiteral("未知原因"));
    }
    if (summary_.video.enabled && aviOffsets_.size() != n) {
        if (error) {
            *error = QStringLiteral("video.avi 帧数（%1）与 sync.csv 行数（%2）不符")
                         .arg(aviOffsets_.size()).arg(n);
        }
        summary_.notes << QStringLiteral("video: AVI 帧数 %1 ≠ sync 行数 %2")
                           .arg(aviOffsets_.size()).arg(n);
        summary_.video.enabled = false;
    }

    if (checkFixed(summary_.huawei, 0, "huawei")) {
        huaweiFile_.setFileName(summary_.huawei.file);
        if (!huaweiFile_.open(QIODevice::ReadOnly)) {
            summary_.huawei.enabled = false;
        }
    }
    if (checkFixed(summary_.ti, 0, "ti")) {
        tiFile_.setFileName(summary_.ti.file);
        if (!tiFile_.open(QIODevice::ReadOnly)) {
            summary_.ti.enabled = false;
        }
    }
    if (summary_.depth.enabled && summary_.video.enabled) {
        const qint64 fb = qint64(summary_.videoWidth) * summary_.videoHeight * 2;
        if (fb > 0 && checkFixed(summary_.depth, fb, "depth")) {
            depthFile_.setFileName(summary_.depth.file);
            if (!depthFile_.open(QIODevice::ReadOnly)) {
                summary_.depth.enabled = false;
            }
        } else {
            summary_.depth.enabled = false;
        }
    } else if (summary_.depth.enabled) {
        // 没有 video.avi 就无从知道 Z16 的宽高，不能瞎猜帧长
        summary_.depth.enabled = false;
        summary_.notes << QStringLiteral("depth: 没有可用的 video.avi 无法确定 Z16 宽高");
    }
    if (checkFixed(summary_.infrared, 256 * 192 * 2, "infrared")) {
        infraredFile_.setFileName(summary_.infrared.file);
        if (!infraredFile_.open(QIODevice::ReadOnly)) {
            summary_.infrared.enabled = false;
        }
    }
    if (summary_.video.enabled) {
        aviFile_.setFileName(summary_.video.file);
        if (!aviFile_.open(QIODevice::ReadOnly)) {
            summary_.video.enabled = false;
        }
    }

    const Channel *all[] = {&summary_.video, &summary_.depth, &summary_.huawei,
                            &summary_.ti, &summary_.infrared};
    const char *names[] = {"video", "depth", "huawei", "ti", "infrared"};
    for (int i = 0; i < 5; ++i) {
        if (!all[i]->enabled) {
            summary_.disabled << QString::fromLatin1(names[i]);
        }
    }
    if (summary_.disabled.isEmpty() && !error) {
        // 全通道就绪时不写错误，调用方看 summary 即可
    }
    return true;
}

bool CaptureReplay::readSync(QString *error)
{
    const QString path = QDir(summary_.dir).filePath(QStringLiteral("sync.csv"));
    QFile f(path);
    if (!f.open(QIODevice::ReadOnly | QFile::Text)) {
        if (error) {
            *error = QStringLiteral("找不到 sync.csv：%1").arg(path);
        }
        return false;
    }
    QTextStream in(&f);
    const QStringList headerLine = in.readLine().split(',');
    QVector<QString> header;
    for (const QString &s : headerLine) {
        header << cleanHeader(s);
    }
    // 旧结构用 *Idx / refOffsetMs，帧边界在各自的时间戳表里，这里不予支持
    if (header.contains(QStringLiteral("refOffsetMs"))
        || header.contains(QStringLiteral("huaweiIdx"))) {
        if (error) {
            *error = QStringLiteral("这是旧版采集目录（sync.csv 用 *Idx 列），"
                                    "请用新版程序重新采集后再回放");
        }
        return false;
    }
    const int colTs = columnIndex(header, QStringLiteral("tsMs"));
    const int colOff = columnIndex(header, QStringLiteral("offsetMs"));
    const int colRef = columnIndex(header, QStringLiteral("refModality"));
    if (colTs < 0 || colOff < 0) {
        if (error) {
            *error = QStringLiteral("sync.csv 缺少 tsMs / offsetMs 列");
        }
        return false;
    }

    struct Col
    {
        Channel *channel;
        int index;
    };
    const Col cols[] = {
        {&summary_.video,    columnIndex(header, QStringLiteral("videoTsMs"))},
        {&summary_.depth,    columnIndex(header, QStringLiteral("depthTsMs"))},
        {&summary_.huawei,   columnIndex(header, QStringLiteral("huaweiTsMs"))},
        {&summary_.ti,       columnIndex(header, QStringLiteral("tiTsMs"))},
        {&summary_.infrared, columnIndex(header, QStringLiteral("infraredTsMs"))},
    };

    QVector<qint64> rawOff;
    QVector<bool> seen(5, false);
    qint64 firstTs = 0, firstOff = 0;
    bool first = true;
    while (!in.atEnd()) {
        const QString line = in.readLine().trimmed();
        if (line.isEmpty()) {
            continue;
        }
        const QStringList row = line.split(',');
        const QString offText = cell(row, colOff);
        if (offText.isEmpty()) {
            continue;
        }
        bool ok = false;
        const qint64 off = offText.toLongLong(&ok);
        if (!ok) {
            continue;
        }
        if (first) {
            firstTs = cell(row, colTs).toLongLong();
            firstOff = off;
            summary_.refModality = cell(row, colRef);
            first = false;
        }
        rawOff << off;
        // 列里出现时间戳才算这一路启用；文件在 load() 里再逐路核对
        for (int i = 0; i < 5; ++i) {
            if (cols[i].index >= 0 && !cell(row, cols[i].index).isEmpty()) {
                seen[i] = true;
            }
        }
    }
    if (rawOff.isEmpty()) {
        if (error) {
            *error = QStringLiteral("sync.csv 没有数据行");
        }
        return false;
    }
    summary_.frames = rawOff.size();
    Channel *chs[5] = {&summary_.video, &summary_.depth, &summary_.huawei,
                       &summary_.ti, &summary_.infrared};
    const char *names[5] = {"video", "depth", "huawei", "ti", "infrared"};
    for (int i = 0; i < 5; ++i) {
        if (!seen[i]) {
            chs[i]->enabled = false;
            chs[i]->file.clear();
            summary_.notes << QStringLiteral("%1: sync.csv 对应列为空或不存在")
                               .arg(QLatin1String(names[i]));
        }
    }

    // 归一化到第一帧：回放启动后立即出首帧，不必干等录制起点的那 100 多毫秒
    for (qint64 off : rawOff) {
        offsetsMs_ << (off - firstOff);
    }
    summary_.durationMs = offsetsMs_.last() - offsetsMs_.first();
    Q_UNUSED(firstTs)
    return true;
}

bool CaptureReplay::indexAvi(QString *error)
{
    QFile f(summary_.video.file);
    if (!f.open(QIODevice::ReadOnly)) {
        if (error) {
            *error = f.errorString();
        }
        return false;
    }
    const qint64 total = f.size();
    std::function<void(qint64, qint64, bool)> walk = [&](qint64 start, qint64 end, bool inMovi) {
        qint64 pos = start;
        while (pos + 8 <= end) {
            f.seek(pos);
            const QByteArray head = f.read(8);
            if (head.size() < 8) {
                break;
            }
            const QByteArray fourcc = head.left(4);
            // char 是有符号的：0xC9 这类字节必须先转 quint8 再移位，
            // 否则拼出来的长度会变成 4 GB，索引在第一帧就跳出文件
            const quint32 size = quint32(quint8(head[4]))
                                 | (quint32(quint8(head[5])) << 8)
                                 | (quint32(quint8(head[6])) << 16)
                                 | (quint32(quint8(head[7])) << 24);
            const qint64 payload = pos + 8;
            if (fourcc == QByteArray("LIST")) {
                QByteArray type;
                if (payload + 4 <= end) {
                    f.seek(payload);
                    type = f.read(4);
                }
                walk(payload + 4, qMin(end, payload + qint64(size)), type == QByteArray("movi"));
            } else if (fourcc == QByteArray("avih") && size >= 40) {
                f.seek(payload + 32);
                const QByteArray wh = f.read(8);
                if (wh.size() == 8) {
                    auto u32 = [&](int i) {
                        return quint32(quint8(wh[i])) | (quint32(quint8(wh[i + 1])) << 8)
                               | (quint32(quint8(wh[i + 2])) << 16)
                               | (quint32(quint8(wh[i + 3])) << 24);
                    };
                    summary_.videoWidth = int(u32(0));
                    summary_.videoHeight = int(u32(4));
                }
            } else if (inMovi && fourcc == QByteArray("00dc")) {
                aviOffsets_ << payload;
                aviSizes_ << qint64(size);
            }
            pos = payload + qint64(size) + (size & 1);
        }
    };
    walk(12, total, false);
    f.close();
    if (aviOffsets_.isEmpty()) {
        if (error) {
            *error = QStringLiteral("video.avi 里没有 MJPEG 帧（00dc）");
        }
        return false;
    }
    return true;
}

QByteArray CaptureReplay::readAt(QFile &file, qint64 offset, qint64 size)
{
    if (offset < 0 || size <= 0 || !file.isOpen()) {
        return QByteArray();
    }
    if (!file.seek(offset)) {
        return QByteArray();
    }
    return file.read(int(size));
}

QImage CaptureReplay::renderDepth(const QByteArray &z16) const
{
    const int w = summary_.videoWidth;
    const int h = summary_.videoHeight;
    if (w <= 0 || h <= 0 || z16.size() < w * h * 2) {
        return QImage();
    }
    const auto *z = reinterpret_cast<const quint16 *>(z16.constData());
    // 隔点取 1%/99% 百分位，避开少数飞点把整幅图压成一片蓝
    std::vector<quint16> sample;
    sample.reserve(4096);
    const int step = qMax(1, (w * h) / 4096);
    for (int i = 0; i < w * h; i += step) {
        sample.push_back(z[i]);
    }
    std::sort(sample.begin(), sample.end());
    const quint16 lo = sample[sample.size() / 100];
    const quint16 hi = sample[sample.size() * 99 / 100];
    const double span = qMax(1, int(hi) - int(lo));

    QImage img(w, h, QImage::Format_RGB32);
    for (int y = 0; y < h; ++y) {
        QRgb *dst = reinterpret_cast<QRgb *>(img.scanLine(y));
        for (int x = 0; x < w; ++x) {
            dst[x] = depthColor((double(z[y * w + x]) - lo) / span);
        }
    }
    return img;
}

void CaptureReplay::deliverOne(int index, qint64 tsMs)
{
    const qint64 ts = tsMs;
    if (summary_.huawei.enabled && index < summary_.frames) {
        const QByteArray bytes = readAt(huaweiFile_, index * summary_.huawei.frameBytes,
                                        summary_.huawei.frameBytes);
        if (!bytes.isEmpty()) {
            ++delivered_[0];
            emit huaweiFrame(bytes, ts);
        }
    }
    if (summary_.ti.enabled && index < summary_.frames) {
        const QByteArray adc = readAt(tiFile_, index * summary_.ti.frameBytes,
                                      summary_.ti.frameBytes);
        if (!adc.isEmpty()) {
            ++delivered_[1];
            emit tiFrame(adc, ts);
        }
    }
    if (summary_.video.enabled && index < aviOffsets_.size()) {
        const QByteArray jpg = readAt(aviFile_, aviOffsets_[index], aviSizes_[index]);
        const QImage img = QImage::fromData(jpg, "JPG");
        if (!img.isNull()) {
            ++delivered_[2];
            emit videoFrame(img, ts);
        }
    }
    if (summary_.depth.enabled && index < summary_.frames) {
        const QByteArray z16 = readAt(depthFile_, index * summary_.depth.frameBytes,
                                      summary_.depth.frameBytes);
        const QImage img = renderDepth(z16);
        if (!img.isNull()) {
            ++delivered_[3];
            emit depthFrame(img, ts);
        }
    }
    if (summary_.infrared.enabled && index < summary_.frames) {
        const QByteArray raw = readAt(infraredFile_, index * summary_.infrared.frameBytes,
                                      summary_.infrared.frameBytes);
        if (raw.size() == int(summary_.infrared.frameBytes)) {
            ++delivered_[4];
            emit infraredFrame(IrCameraController::renderRaw(raw, 256, 192, 1), ts);
        }
    }
    emit progress(index + 1, summary_.frames);
}

void CaptureReplay::tick()
{
    if (summary_.frames <= 0) {
        stop();
        return;
    }
    const qint64 now = clock_.elapsed();
    if (loopAt_ > 0) {
        if (now < loopAt_) {
            return;
        }
        loopAt_ = -1;
        next_ = 0;
        clock_.restart();
        resetCounters();
        emit loopRestarted();
        return;
    }
    // 一次 tick 可能跨过多帧（界面卡了一下），全部补投，保持时间轴不漂移
    while (next_ < summary_.frames && offsetsMs_[next_] <= now) {
        // 下游（尤其 TI RD worker 的节流）要求时间戳单调递增，循环回卷也不能倒退
        deliverOne(next_, baseMs_ + wallClock_.elapsed());
        ++next_;
    }
    if (next_ >= summary_.frames) {
        // 循环回放：停在最后一帧一小会儿，再从头开始
        loopAt_ = now + qMax(80, int(summary_.durationMs / 20));
    }
}

void CaptureReplay::start()
{
    if (summary_.frames <= 0 || timer_.isActive()) {
        return;
    }
    resetCounters();
    next_ = 0;
    loopAt_ = -1;
    clock_.restart();
    timer_.start(10);
}

void CaptureReplay::stop()
{
    if (timer_.isActive()) {
        timer_.stop();
        emit playbackStopped();
    }
}

void CaptureReplay::resetCounters()
{
    for (int i = 0; i < 5; ++i) {
        delivered_[i] = 0;
    }
}
