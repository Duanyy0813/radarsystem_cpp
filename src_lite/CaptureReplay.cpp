#include "CaptureReplay.h"

#include "IrCameraController.h"
#include "RealSenseController.h"   // colorizeDepthPreview：与实时预览同一伪彩实现
#include "SkyRelyRadar.h"          // 点云解析与渲染：与实时链路共用

#include <QDir>
#include <QFile>
#include <QTextStream>
#include <QDateTime>

#include <algorithm>
#include <cstring>
#include <functional>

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

quint32 leU32(const char *p)
{
    return quint32(quint8(p[0])) | (quint32(quint8(p[1])) << 8)
           | (quint32(quint8(p[2])) << 16) | (quint32(quint8(p[3])) << 24);
}

float leF32(const char *p)
{
    const quint32 bits = leU32(p);
    float v = 0.0f;
    std::memcpy(&v, &bits, sizeof(v));
    return v;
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
    presentMask_.clear();
    aviOffsets_.clear();
    aviSizes_.clear();
    skyOffsets_.clear();
    skySizes_.clear();
    skyRangeRes_.clear();
    skyVelRes_.clear();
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
        {&summary_.sky,      "skyrely.dat",   nullptr},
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

    // 逐路核对定长帧，不对的通道直接停用（日志里会给原因），不让坏数据污染显示。
    // 期望帧数 = sync.csv 里该列非空的行数（该路缺帧的那些行没有对应数据帧）。
    auto checkFixed = [&](int bit, Channel &ch, qint64 frameBytes,
                          const char *name) -> bool {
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
        const qint64 count = storedFrames(bit);
        if (count <= 0) {
            ch.enabled = false;
            summary_.notes << QStringLiteral("%1: sync.csv 没有任何有效帧").arg(QLatin1String(name));
            return false;
        }
        if (frameBytes > 0) {
            if (bytes != count * frameBytes) {
                ch.enabled = false;
                summary_.notes << QStringLiteral("%1: 文件 %2 B ≠ 帧数 %3 × 每帧 %4")
                                   .arg(QLatin1String(name)).arg(bytes).arg(count).arg(frameBytes);
                return false;
            }
            ch.frameBytes = frameBytes;
        } else {
            if (bytes <= 0 || bytes % count != 0) {
                ch.enabled = false;
                summary_.notes << QStringLiteral("%1: 文件 %2 B 不能按 %3 帧整除")
                                   .arg(QLatin1String(name)).arg(bytes).arg(count);
                return false;
            }
            ch.frameBytes = bytes / count;
        }
        return true;
    };

    // 视频先索引，拿到宽高才能核对 depth.raw 的帧长
    if (summary_.video.enabled && !indexAvi(error)) {
        summary_.video.enabled = false;
        summary_.notes << QStringLiteral("video: AVI 索引失败：%1")
                           .arg(error ? *error : QStringLiteral("未知原因"));
    }
    if (summary_.video.enabled && aviOffsets_.size() != storedFrames(0)) {
        if (error) {
            *error = QStringLiteral("video.avi 帧数（%1）与 sync.csv 有效 video 行数（%2）不符")
                         .arg(aviOffsets_.size()).arg(storedFrames(0));
        }
        summary_.notes << QStringLiteral("video: AVI 帧数 %1 ≠ sync 有效行 %2")
                           .arg(aviOffsets_.size()).arg(storedFrames(0));
        summary_.video.enabled = false;
    }

    if (checkFixed(2, summary_.huawei, 0, "huawei")) {
        huaweiFile_.setFileName(summary_.huawei.file);
        if (!huaweiFile_.open(QIODevice::ReadOnly)) {
            summary_.huawei.enabled = false;
        }
    }
    if (checkFixed(3, summary_.ti, 0, "ti")) {
        tiFile_.setFileName(summary_.ti.file);
        if (!tiFile_.open(QIODevice::ReadOnly)) {
            summary_.ti.enabled = false;
        }
    }
    if (summary_.depth.enabled && summary_.video.enabled) {
        const qint64 fb = qint64(summary_.videoWidth) * summary_.videoHeight * 2;
        if (fb > 0 && checkFixed(1, summary_.depth, fb, "depth")) {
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
    if (checkFixed(4, summary_.infrared, 256 * 192 * 2, "infrared")) {
        infraredFile_.setFileName(summary_.infrared.file);
        if (!infraredFile_.open(QIODevice::ReadOnly)) {
            summary_.infrared.enabled = false;
        }
    }
    if (summary_.sky.enabled) {
        if (indexSky(error)) {
            skyFile_.setFileName(summary_.sky.file);
            if (!skyFile_.open(QIODevice::ReadOnly)) {
                summary_.sky.enabled = false;
            }
        } else {
            summary_.sky.enabled = false;
        }
    }
    if (summary_.video.enabled) {
        aviFile_.setFileName(summary_.video.file);
        if (!aviFile_.open(QIODevice::ReadOnly)) {
            summary_.video.enabled = false;
        }
    }

    const Channel *all[] = {&summary_.video, &summary_.depth, &summary_.huawei,
                            &summary_.ti, &summary_.infrared, &summary_.sky};
    const char *names[] = {"video", "depth", "huawei", "ti", "infrared", "sky"};
    for (int i = 0; i < 6; ++i) {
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
        {&summary_.sky,      columnIndex(header, QStringLiteral("skyTsMs"))},
    };

    QVector<qint64> rawOff;
    QVector<bool> seen(6, false);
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
        // 列里有时间戳才算这一路在这一组有帧；文件在 load() 里再逐路核对。
        // mask 决定该行要不要给这一路投帧（缺帧的组该列留空）。
        quint8 mask = 0;
        for (int i = 0; i < 6; ++i) {
            if (cols[i].index >= 0 && !cell(row, cols[i].index).isEmpty()) {
                mask = quint8(mask | (1 << i));
                seen[i] = true;
            }
        }
        presentMask_ << mask;
    }
    if (rawOff.isEmpty()) {
        if (error) {
            *error = QStringLiteral("sync.csv 没有数据行");
        }
        return false;
    }
    summary_.frames = rawOff.size();
    Channel *chs[6] = {&summary_.video, &summary_.depth, &summary_.huawei,
                       &summary_.ti, &summary_.infrared, &summary_.sky};
    const char *names[6] = {"video", "depth", "huawei", "ti", "infrared", "sky"};
    for (int i = 0; i < 6; ++i) {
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

bool CaptureReplay::indexSky(QString *error)
{
    QFile f(summary_.sky.file);
    if (!f.open(QIODevice::ReadOnly)) {
        if (error) {
            *error = f.errorString();
        }
        summary_.notes << QStringLiteral("sky: 文件打不开");
        return false;
    }
    const QByteArray data = f.readAll();
    f.close();

    qint64 pos = 0;
    while (pos + 16 <= data.size()) {
        if (std::memcmp(data.constData() + pos, "SKYR", 4) != 0) {
            const qint64 next = data.indexOf("SKYR", int(pos + 1));
            if (next < 0) {
                break;
            }
            pos = next;
            continue;
        }
        const quint32 len = leU32(data.constData() + pos + 4);
        if (len < 12 || len > 65536 || pos + 16 + qint64(len) > data.size()) {
            const qint64 next = data.indexOf("SKYR", int(pos + 1));
            if (next < 0) {
                break;
            }
            pos = next;
            continue;
        }
        skyOffsets_ << (pos + 16);
        skySizes_ << int(len);
        skyRangeRes_ << leF32(data.constData() + pos + 8);
        skyVelRes_ << leF32(data.constData() + pos + 12);
        pos += 16 + qint64(len);
    }

    if (skyOffsets_.isEmpty()) {
        summary_.notes << QStringLiteral("sky: skyrely.dat 里没有 SKYR 记录");
        return false;
    }
    if (skyOffsets_.size() != storedFrames(5)) {
        summary_.notes << QStringLiteral("sky: 记录数 %1 ≠ sync 有效 sky 行数 %2")
                              .arg(skyOffsets_.size()).arg(storedFrames(5));
        return false;
    }
    summary_.sky.frameBytes = 0; // 变长记录，按索引取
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
    // 与实时采集预览共用同一伪彩实现（固定 3 m 量程 LUT、无效 0 深灰），
    // 不再逐帧自适应——否则回放观感随场景漂移，且与采集时看到的颜色不符。
    // scale 用出厂默认 0.001 m/LSB，与采集帧 depthScale 一致（D4xx 固定）。
    return colorizeDepthPreview(z16.constData(), w, h,
                                RealSense::kDefaultDepthScale, nullptr);
}

void CaptureReplay::deliverOne(int index, qint64 tsMs)
{
    const qint64 ts = tsMs;
    const quint8 mask = presentMask_.value(index, 0);
    // 该路在这一组没有对齐帧（sync 列为空）：不投，也不推进它的游标
    if (summary_.huawei.enabled && (mask & 0x04)) {
        const QByteArray bytes = readAt(huaweiFile_, qint64(cursor_[2]++) * summary_.huawei.frameBytes,
                                        summary_.huawei.frameBytes);
        if (!bytes.isEmpty()) {
            ++delivered_[0];
            emit huaweiFrame(bytes, ts);
        }
    }
    if (summary_.ti.enabled && (mask & 0x08)) {
        const QByteArray adc = readAt(tiFile_, qint64(cursor_[3]++) * summary_.ti.frameBytes,
                                      summary_.ti.frameBytes);
        if (!adc.isEmpty()) {
            ++delivered_[1];
            emit tiFrame(adc, ts);
        }
    }
    if (summary_.video.enabled && (mask & 0x01)) {
        const int k = cursor_[0]++;
        if (k < aviOffsets_.size()) {
            const QByteArray jpg = readAt(aviFile_, aviOffsets_[k], aviSizes_[k]);
            const QImage img = QImage::fromData(jpg, "JPG");
            if (!img.isNull()) {
                ++delivered_[2];
                emit videoFrame(img, ts);
            }
        }
    }
    if (summary_.depth.enabled && (mask & 0x02)) {
        const QByteArray z16 = readAt(depthFile_, qint64(cursor_[1]++) * summary_.depth.frameBytes,
                                      summary_.depth.frameBytes);
        const QImage img = renderDepth(z16);
        if (!img.isNull()) {
            ++delivered_[3];
            emit depthFrame(img, ts);
        }
    }
    if (summary_.infrared.enabled && (mask & 0x10)) {
        const QByteArray raw = readAt(infraredFile_,
                                      qint64(cursor_[4]++) * summary_.infrared.frameBytes,
                                      summary_.infrared.frameBytes);
        if (raw.size() == int(summary_.infrared.frameBytes)) {
            ++delivered_[4];
            emit infraredFrame(IrCameraController::renderRaw(raw, 256, 192, 1), ts);
        }
    }
    if (summary_.sky.enabled && (mask & 0x20)) {
        const int k = cursor_[5]++;
        if (k < skyOffsets_.size()) {
            const QByteArray raw = readAt(skyFile_, skyOffsets_.at(k), skySizes_.at(k));
            SkyRelyFrame frame;
            if (SkyRelyParser::parseFrame(raw, skyRangeRes_.at(k), skyVelRes_.at(k),
                                          &frame)) {
                frame.tsMs = ts;
                ++delivered_[5];
                emit skyFrame(frame, ts);
            }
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

qint64 CaptureReplay::storedFrames(int channel) const
{
    if (channel < 0 || channel >= 6) {
        return 0;
    }
    const quint8 bit = quint8(1 << channel);
    qint64 n = 0;
    for (quint8 m : presentMask_) {
        if (m & bit) {
            ++n;
        }
    }
    return n;
}

void CaptureReplay::resetCounters()
{
    for (int i = 0; i < 6; ++i) {
        delivered_[i] = 0;
        cursor_[i] = 0;
    }
}
