#include "RecordingManager.h"

#include "AppPaths.h"
#include "RadarParser.h"

#include <QCoreApplication>
#include <QDir>
#include <QJsonArray>
#include <QJsonDocument>
#include <QtEndian>

#include <algorithm>
#include <cmath>

namespace
{
// 整帧切片必须与解析器用同一个帧长，否则 raw 与 csv 会按不同的边界切帧。
// 以后帧长改成运行时学习，这里会编译失败提醒同步。
static_assert(RawFrameSlicer::kChirpsPerFrame == RadarProtocol::kChirpsPerFrame,
              "RawFrameSlicer and RadarParser must agree on chirps per frame");

// 小端字节辅助：AVI/BITMAPINFOHEADER 均为小端
void appendU32(QByteArray &ba, quint32 v)
{
    const quint32 le = qToLittleEndian(v);
    ba.append(reinterpret_cast<const char *>(&le), 4);
}

void appendU16(QByteArray &ba, quint16 v)
{
    const quint16 le = qToLittleEndian(v);
    ba.append(reinterpret_cast<const char *>(&le), 2);
}

void appendFourcc(QByteArray &ba, const char *c)
{
    ba.append(c, 4);
}

void patchU32(QFile &file, qint64 pos, quint32 v)
{
    if (!file.seek(pos)) {
        return;
    }
    const quint32 le = qToLittleEndian(v);
    file.write(reinterpret_cast<const char *>(&le), 4);
}

// 一个雷达帧在串口线上占多少字节，用来判断"这一帧的字节是否全在录制窗口内"。
// 串口包（ICLH…ICLT）每包带 2 个 chirp：包头 8 + 包尾 4 + 2×(chirp 头 4 +
// 采样 2×samples + chirp 尾 4)。合并后每 chirp 是 2×samples + 14 字节。
// 3072 chirps × 128 采样 → 3072×270 = 829,440 字节，与真机 raw 实测一致。
qint64 frameWireBytes(int chirps, int samples)
{
    if (chirps <= 0 || samples <= 0) {
        return 0;
    }
    return qint64(chirps) * (2 * qint64(samples) + 14);
}
} // namespace

// ---------- MjpegAviWriter ----------

bool MjpegAviWriter::open(const QString &path, int width, int height)
{
    if (width <= 0 || height <= 0) {
        return false;
    }
    file_.setFileName(path);
    if (!file_.open(QIODevice::ReadWrite)) {
        return false;
    }
    width_ = width;
    height_ = height;
    frames_ = 0;
    maxChunkSize_ = 0;
    firstTsMs_ = -1;
    lastTsMs_ = -1;
    fps_ = 10.0;
    idx_.clear();

    // 固定 224 字节头（布局见头文件常量），回填点先写 0，close() 时补
    QByteArray h;
    h.reserve(224);
    appendFourcc(h, "RIFF");
    appendU32(h, 0);                       // riffSize（回填）
    appendFourcc(h, "AVI ");
    appendFourcc(h, "LIST");
    appendU32(h, 192);                     // hdrl LIST 尺寸（固定）
    appendFourcc(h, "hdrl");
    appendFourcc(h, "avih");
    appendU32(h, 56);                      // avih 尺寸
    appendU32(h, 0);                       // dwMicroSecPerFrame（回填）
    appendU32(h, 0);                       // dwMaxBytesPerSec
    appendU32(h, 0);                       // dwPaddingGranularity
    appendU32(h, 0x10);                    // dwFlags = AVIF_HASINDEX
    appendU32(h, 0);                       // dwTotalFrames（回填）
    appendU32(h, 0);                       // dwInitialFrames
    appendU32(h, 1);                       // dwStreams
    appendU32(h, 0);                       // dwSuggestedBufferSize（回填）
    appendU32(h, quint32(width_));         // dwWidth
    appendU32(h, quint32(height_));       // dwHeight
    for (int i = 0; i < 4; ++i) {
        appendU32(h, 0);                   // dwReserved[4]
    }
    appendFourcc(h, "LIST");
    appendU32(h, 116);                     // strl LIST 尺寸（固定）
    appendFourcc(h, "strl");
    appendFourcc(h, "strh");
    appendU32(h, 56);                      // strh 尺寸
    appendFourcc(h, "vids");
    appendFourcc(h, "MJPG");
    appendU32(h, 0);                       // dwFlags
    appendU16(h, 0);                       // wPriority
    appendU16(h, 0);                       // wLanguage
    appendU32(h, 0);                       // dwInitialFrames
    appendU32(h, 1000);                    // dwScale（回填，fps = rate/scale）
    appendU32(h, 0);                       // dwRate（回填）
    appendU32(h, 0);                       // dwStart
    appendU32(h, 0);                       // dwLength（回填 = 帧数）
    appendU32(h, 0);                       // dwSuggestedBufferSize（回填）
    appendU32(h, 0xFFFFFFFF);              // dwQuality
    appendU32(h, 0);                       // dwSampleSize
    appendU16(h, 0);                       // rcFrame left
    appendU16(h, 0);                       // rcFrame top
    appendU16(h, quint16(width_));         // rcFrame right
    appendU16(h, quint16(height_));        // rcFrame bottom
    appendFourcc(h, "strf");
    appendU32(h, 40);                      // BITMAPINFOHEADER 尺寸
    appendU32(h, 40);                      // biSize
    appendU32(h, quint32(width_));         // biWidth
    appendU32(h, quint32(height_));        // biHeight
    appendU16(h, 1);                       // biPlanes
    appendU16(h, 24);                      // biBitCount
    appendFourcc(h, "MJPG");               // biCompression
    appendU32(h, quint32(width_) * quint32(height_) * 3); // biSizeImage
    appendU32(h, 0);                       // biXPelsPerMeter
    appendU32(h, 0);                       // biYPelsPerMeter
    appendU32(h, 0);                       // biClrUsed
    appendU32(h, 0);                       // biClrImportant
    appendFourcc(h, "LIST");
    appendU32(h, 0);                       // movi LIST 尺寸（回填）
    appendFourcc(h, "movi");
    Q_ASSERT(h.size() == 224);
    return file_.write(h) == h.size();
}

int MjpegAviWriter::addFrame(const QByteArray &jpeg, qint64 tsMs)
{
    // JPEG 字节流直接入 AVI：不解码、不重编码，保持摄像头采集的原始分辨率
    if (!file_.isOpen() || jpeg.size() < 2
        || quint8(jpeg[0]) != 0xFF || quint8(jpeg[1]) != 0xD8) { // SOI 校验
        return -1;
    }

    const qint64 chunkFourccPos = file_.pos();
    QByteArray hdr;
    hdr.reserve(8);
    appendFourcc(hdr, "00dc");
    appendU32(hdr, quint32(jpeg.size()));
    file_.write(hdr);
    file_.write(jpeg);
    if (jpeg.size() & 1) {
        file_.write("\0", 1); // chunk 必须偶数对齐
    }

    idx_.append({quint32(chunkFourccPos - kMoviFourccPos), quint32(jpeg.size())});
    maxChunkSize_ = qMax(maxChunkSize_, quint32(jpeg.size()));
    if (firstTsMs_ < 0) {
        firstTsMs_ = tsMs;
    }
    lastTsMs_ = tsMs;
    return frames_++;
}

bool MjpegAviWriter::close()
{
    if (!file_.isOpen()) {
        return true;
    }
    if (frames_ == 0) {
        file_.close();
        file_.remove(); // 没有视频帧，不产出空视频
        return true;
    }

    if (frames_ >= 2 && lastTsMs_ > firstTsMs_) {
        fps_ = (frames_ - 1) * 1000.0 / double(lastTsMs_ - firstTsMs_);
    }
    fps_ = std::clamp(fps_, 1.0, 120.0);
    const quint32 rate = quint32(std::lround(fps_ * 1000.0));
    const quint32 microSecPerFrame = quint32(std::lround(1.0e6 / fps_));

    // movi LIST 尺寸 = 'movi' fourcc + 全部帧 chunk（含奇数补齐字节）
    const qint64 moviEnd = file_.pos();
    const quint32 moviSize = quint32(moviEnd - kMoviFourccPos);
    patchU32(file_, kMoviListSizePos, moviSize);

    patchU32(file_, kAvihMicroSecPerFramePos, microSecPerFrame);
    patchU32(file_, kAvihTotalFramesPos, quint32(frames_));
    patchU32(file_, kAvihSuggestedBufferPos, maxChunkSize_ + 8);
    patchU32(file_, kStrhScalePos, 1000);
    patchU32(file_, kStrhRatePos, rate);
    patchU32(file_, kStrhLengthPos, quint32(frames_));
    patchU32(file_, kStrhSuggestedBufferPos, maxChunkSize_ + 8);

    // idx1 索引（表项偏移相对 'movi' fourcc 起点）
    file_.seek(moviEnd);
    QByteArray idx;
    idx.reserve(8 + idx_.size() * 16);
    appendFourcc(idx, "idx1");
    appendU32(idx, quint32(idx_.size() * 16));
    for (const IdxEntry &e : idx_) {
        appendFourcc(idx, "00dc");
        appendU32(idx, 0x10); // AVIIF_KEYFRAME，MJPEG 全关键帧
        appendU32(idx, e.offset);
        appendU32(idx, e.size);
    }
    file_.write(idx);

    // RIFF 总尺寸（写完 idx1 后即最终文件尺寸）
    patchU32(file_, kRiffSizePos, quint32(file_.size() - 8));

    file_.flush();
    file_.close();
    return true;
}

// ---------- RecordingWriter ----------

bool RecordingWriter::start(const RecordWriterConfig &cfg)
{
    cfg_ = cfg;
    groupsSaved_ = 0;
    rawFlushMb_ = 0;
    skippedBundles_ = 0;
    firstGroupAnnounced_ = false;
    syncHeaderWritten_ = false;
    huaweiFrameQueue_.clear();
    huaweiFrames_ = 0;
    huaweiBytes_ = 0;
    depthBytes_ = 0;
    depthWidth_ = 0;
    depthHeight_ = 0;
    depthScale_ = 0.0;
    tiFramesIn_ = 0;
    tiBytes_ = 0;
    tiGapFrames_ = 0;
    tiFirstTsMs_ = 0;
    tiLastTsMs_ = 0;

    video_.close(); // 上一次采集残留（正常为已关闭状态）
    rawFile_.close();
    pointsJsonl_.close();
    depthFile_.close();
    tiFile_.close();
    syncCsv_.close();

    const QDir dir(cfg_.dirPath);
    if (!dir.mkpath(QStringLiteral("."))) {
        emit ioError(QStringLiteral("无法创建采集目录: %1").arg(cfg_.dirPath));
        return false;
    }

    // 对齐引擎：本次启用了哪几路就只配哪几路，没启用的通道三列在 sync.csv 里留空。
    // 视频/深度/华为/ TI 四路的帧都从这里过一道 —— 配上了才写文件。
    align_.reset(cfg_.t0Ms);
    align_.setEmit([this](const SessionAligner::Group &g) { commitGroup(g); });
    align_.enable(SessionAligner::Video, cfg_.saveVideo);
    align_.enable(SessionAligner::Depth, cfg_.saveDepth);
    align_.enable(SessionAligner::Huawei, cfg_.saveRadar || cfg_.savePoints);
    align_.enable(SessionAligner::Ti, !cfg_.tiParams.isEmpty());

    // 串口原始字节：整个采集窗口内先按帧切好，完整帧只进待配对队列，不直接落盘。
    // 录制起止几乎必然落在某帧传输中途，那一帧的头/尾字节在窗口外，切出来是残帧。
    if (cfg_.saveRadar) {
        rawFile_.setFileName(dir.filePath(QStringLiteral("huawei.dat")));
        if (!rawFile_.open(QIODevice::WriteOnly)) {
            emit ioError(QStringLiteral("无法创建 huawei.dat: %1").arg(rawFile_.errorString()));
            return false;
        }
        rawSlicer_.begin([this](const char *data, std::size_t size) {
            // 切出一整帧：先存着，等雷达解析结果给出这一帧的采集时刻，
            // 再作为一个候选帧进对齐引擎（字节和时刻必须凑到一起）。
            huaweiFrameQueue_.append(QByteArray(data, int(size)));
            return true;
        });
    } else {
        rawFile_.setFileName(QString());
        rawSlicer_.begin({});
    }

    // CFAR/点云关闭时不建 points.jsonl：没有点云可言，空文件只会让
    // 下游误以为"采集到了 0 个点"，不如干脆不产出。
    if (cfg_.savePoints) {
        pointsJsonl_.setFileName(dir.filePath(QStringLiteral("points.jsonl")));
        if (!pointsJsonl_.open(QIODevice::WriteOnly | QIODevice::Text)) {
            emit ioError(QStringLiteral("无法创建 points.jsonl: %1")
                             .arg(pointsJsonl_.errorString()));
            return false;
        }
    } else {
        pointsJsonl_.setFileName(QString());
    }
    return true;
}

void RecordingWriter::openSyncCsv()
{
    if (syncCsv_.isOpen() || syncHeaderWritten_) {
        return;
    }
    const QDir dir(cfg_.dirPath);
    syncCsv_.setFileName(dir.filePath(QStringLiteral("sync.csv")));
    if (!syncCsv_.open(QIODevice::WriteOnly | QIODevice::Text | QIODevice::Truncate)) {
        emit ioError(QStringLiteral("无法创建 sync.csv: %1").arg(syncCsv_.errorString()));
        return;
    }
    // 只有这一份时间记录：四路数据文件的第 i 帧都对应这里第 i 行。
    // 未启用的通道两列同时留空（留空 ≠ 0，避免被读成"第 0 毫秒"）。
    syncCsv_.write("pairIdx,refModality,tsMs,offsetMs,"
                   "videoTsMs,videoErrMs,depthTsMs,depthErrMs,"
                   "huaweiTsMs,huaweiErrMs,tiTsMs,tiErrMs,maxAbsErrMs\n");
    syncHeaderWritten_ = true;
}

void RecordingWriter::writeSyncRow(const SessionAligner::Group &g)
{
    if (!syncCsv_.isOpen()) {
        return;
    }
    static const SessionAligner::Channel kOrder[] = {
        SessionAligner::Video, SessionAligner::Depth,
        SessionAligner::Huawei, SessionAligner::Ti};
    QStringList row;
    row << QString::number(groupsSaved_)
        << QString::fromLatin1(SessionAligner::channelName(align_.anchor()))
        << QString::number(g.refTsMs)
        << QString::number(g.refTsMs - cfg_.t0Ms);
    for (SessionAligner::Channel c : kOrder) {
        if (!align_.enabled(c)) {
            row << QString() << QString();
            continue;
        }
        row << QString::number(g.frames[c].tsMs) << QString::number(g.errMs[c]);
    }
    row << QString::number(g.maxAbsErrMs);
    syncCsv_.write(row.join(QLatin1Char(',')).toUtf8());
    syncCsv_.write("\n");
}

void RecordingWriter::commitGroup(const SessionAligner::Group &g)
{
    const QDir dir(cfg_.dirPath);
    const qint64 refTs = g.refTsMs;

    // ① 视频：AVI 的时刻记成对齐单元时刻，整段视频的节奏就等于锚的节奏，
    //    播放器按写进头的帧率播出来就是真实时间轴（只是帧率变低了）。
    if (cfg_.saveVideo) {
        const SessionAligner::Frame &v = g.frames[SessionAligner::Video];
        if (!v.data.isEmpty()) {
            if (!video_.isOpen()
                && !video_.open(dir.filePath(QStringLiteral("video.avi")), v.width, v.height)) {
                emit ioError(QStringLiteral("无法创建 video.avi"));
            }
            if (video_.isOpen()) {
                video_.addFrame(v.data, refTs);
            }
        }
    }

    // ② 深度：uint16 小端逐帧连续追加，第 i 帧的字节位置 = i × w × h × 2
    if (cfg_.saveDepth) {
        const SessionAligner::Frame &d = g.frames[SessionAligner::Depth];
        if (!d.data.isEmpty()) {
            if (!depthFile_.isOpen()) {
                depthFile_.setFileName(dir.filePath(QStringLiteral("depth.raw")));
                if (!depthFile_.open(QIODevice::WriteOnly)) {
                    emit ioError(QStringLiteral("无法创建 depth.raw: %1")
                                     .arg(depthFile_.errorString()));
                }
            }
            if (depthFile_.isOpen() && depthFile_.write(d.data) == d.data.size()) {
                const qint64 before = depthBytes_;
                depthBytes_ += d.data.size();
                depthWidth_ = d.width;
                depthHeight_ = d.height;
                depthScale_ = d.depthScale;
                // 深度 640x480 ≈ 18 MB/s，每 4 MB flush 一次
                if ((before >> 22) != (depthBytes_ >> 22)) {
                    depthFile_.flush();
                }
            }
        }
    }

    // ③ 华为：整帧串口字节
    if (cfg_.saveRadar) {
        const SessionAligner::Frame &h = g.frames[SessionAligner::Huawei];
        if (!h.data.isEmpty() && rawFile_.isOpen()
            && rawFile_.write(h.data) == h.data.size()) {
            huaweiBytes_ += h.data.size();
            ++huaweiFrames_;
            // 每跨过 1 MB 边界 flush 一次，崩溃时最多丢尾部 1 MB
            const int mb = int(huaweiBytes_ >> 20);
            if (mb != rawFlushMb_) {
                rawFlushMb_ = mb;
                rawFile_.flush();
            }
        }
    }

    // ④ 点云：跟着它所属的华为帧走，帧没对齐上就一起不写
    if (pointsJsonl_.isOpen()) {
        const SessionAligner::Frame &h = g.frames[SessionAligner::Huawei];
        QJsonObject line;
        line[QStringLiteral("pairIdx")] = groupsSaved_;
        line[QStringLiteral("sequence")] = h.sequence;
        line[QStringLiteral("radarTsMs")] = qint64(h.tsMs);
        line[QStringLiteral("pointCount")] = h.pointCount;
        line[QStringLiteral("chirpCount")] = h.chirpCount;
        line[QStringLiteral("sampleCount")] = h.sampleCount;
        QJsonArray pts;
        for (const PointCloudPoint &p : h.points) {
            QJsonObject o;
            o[QStringLiteral("x")] = double(p.x);
            o[QStringLiteral("y")] = double(p.y);
            o[QStringLiteral("z")] = double(p.z);
            o[QStringLiteral("velocity")] = double(p.velocity);
            o[QStringLiteral("intensity")] = double(p.intensity);
            o[QStringLiteral("rangeBin")] = p.rangeBin;
            o[QStringLiteral("dopplerBin")] = p.dopplerBin;
            pts.append(o);
        }
        line[QStringLiteral("points")] = pts;
        pointsJsonl_.write(QJsonDocument(line).toJson(QJsonDocument::Compact));
        pointsJsonl_.write("\n");
    }

    // ⑤ TI ADC：整帧连续追加，第 i 帧的字节位置 = i × 每帧字节
    if (!cfg_.tiParams.isEmpty()) {
        const SessionAligner::Frame &t = g.frames[SessionAligner::Ti];
        if (!t.data.isEmpty()) {
            if (!tiFile_.isOpen()) {
                tiFile_.setFileName(dir.filePath(QStringLiteral("ti.bin")));
                if (!tiFile_.open(QIODevice::WriteOnly)) {
                    emit ioError(QStringLiteral("无法创建 ti.bin: %1")
                                     .arg(tiFile_.errorString()));
                }
            }
            if (tiFile_.isOpen() && tiFile_.write(t.data) == t.data.size()) {
                tiBytes_ += t.data.size();
                if (tiFirstTsMs_ == 0) {
                    tiFirstTsMs_ = t.tsMs;
                }
                tiLastTsMs_ = t.tsMs;
                if ((tiBytes_ >> 22) != ((tiBytes_ - t.data.size()) >> 22)) {
                    tiFile_.flush();
                }
            }
        }
    }

    // ⑥ 对齐结果时间戳：整个会话唯一的逐帧时间记录
    openSyncCsv();
    writeSyncRow(g);
    ++groupsSaved_;

    if (!firstGroupAnnounced_) {
        firstGroupAnnounced_ = true;
        emit firstFrameSaved(QDateTime::currentMSecsSinceEpoch(), refTs,
                             cfg_.saveVideo && !g.frames[SessionAligner::Video].data.isEmpty());
    }
}

void RecordingWriter::appendRaw(const QByteArray &data)
{
    if (data.isEmpty() || !rawFile_.isOpen()) {
        return;
    }
    // 只切帧、不落盘：完整帧进 huaweiBytes_ 等雷达解析结果给出时刻
    rawSlicer_.append(data.constData(), std::size_t(data.size()));
}

void RecordingWriter::saveCameraFrame(qint64 tsMs, const QByteArray &jpeg, const QSize &size)
{
    if (!cfg_.saveVideo || !cfg_.videoFromCameraFrames || jpeg.isEmpty()
        || size.width() <= 0 || size.height() <= 0) {
        return;
    }
    SessionAligner::Frame f;
    f.tsMs = tsMs;
    f.data = jpeg; // 隐式共享，不复制像素
    f.width = size.width();
    f.height = size.height();
    align_.push(SessionAligner::Video, f);
}

void RecordingWriter::saveDepthFrame(qint64 rgbTsMs, qint64 depthTsMs,
                                     int width, int height, double depthScale,
                                     const QByteArray &z16)
{
    Q_UNUSED(rgbTsMs);
    if (!cfg_.saveDepth) {
        return;
    }
    const qint64 expect = qint64(width) * height * 2;
    if (width <= 0 || height <= 0 || expect <= 0 || z16.size() != expect) {
        return;
    }
    SessionAligner::Frame f;
    f.tsMs = depthTsMs;
    f.data = z16;
    f.width = width;
    f.height = height;
    f.depthScale = depthScale;
    align_.push(SessionAligner::Depth, f);
}

void RecordingWriter::saveBundle(const RecordBundle &b)
{
    // 不存华为数据也不存点云时，这个回调没有东西可写（视频由 saveCameraFrame
    // 直接进对齐引擎，不经过这里）
    if (!cfg_.saveRadar && !cfg_.savePoints) {
        return;
    }

    // 不按雷达帧抽视频帧的老模式：视频帧就是这一帧配到的相机帧
    if (cfg_.saveVideo && !cfg_.videoFromCameraFrames && b.hasCam && !b.camJpeg.isEmpty()) {
        SessionAligner::Frame v;
        v.tsMs = b.radarTsMs + b.camOffsetMs; // 相机帧自己的采集时刻
        v.data = b.camJpeg;
        v.width = b.camWidth;
        v.height = b.camHeight;
        align_.push(SessionAligner::Video, v);
    }

    SessionAligner::Frame f;
    f.tsMs = b.radarTsMs;
    f.srcIdx = b.index;
    f.chirpCount = b.chirpCount;
    f.sampleCount = b.sampleCount;
    f.pointCount = b.pointCount;
    f.sequence = b.sequence;
    f.points = b.points;

    if (cfg_.saveRadar) {
        // 串口字节按到达顺序切好排队；这一刻队列空说明这一帧的整帧字节不在
        // 窗口内（录制起点落在它的传输中途），没有数据支撑，不能参与对齐。
        if (huaweiFrameQueue_.isEmpty()) {
            ++skippedBundles_;
            return;
        }
        f.data = huaweiFrameQueue_.takeFirst();
    }
    align_.push(SessionAligner::Huawei, f);
}

void RecordingWriter::saveTiFrame(const QByteArray &frame, qint64 tsMs,
                                  int packetsInFrame, bool gapFilled)
{
    if (cfg_.tiParams.isEmpty() || frame.isEmpty()) {
        return;
    }
    ++tiFramesIn_;
    // 丢包补零的坏帧：字节位置仍然对齐，但相位已不连续，放进对齐单元等于
    // 给下游喂一帧假数据 —— 直接丢弃，只计数（写进 metadata）。
    if (gapFilled) {
        ++tiGapFrames_;
        return;
    }
    SessionAligner::Frame f;
    f.tsMs = tsMs;
    f.srcIdx = tiFramesIn_ - 1;
    f.data = frame;
    f.dcaPackets = packetsInFrame;
    f.gapFilled = gapFilled;
    align_.push(SessionAligner::Ti, f);
}

void RecordingWriter::closeAll()
{
    if (rawFile_.isOpen()) {
        rawFile_.flush();
        rawFile_.close();
    }
    pointsJsonl_.close();
    if (depthFile_.isOpen()) {
        depthFile_.flush();
        depthFile_.close();
    }
    if (tiFile_.isOpen()) {
        tiFile_.flush();
        tiFile_.close();
    }
    if (syncCsv_.isOpen()) {
        syncCsv_.flush();
        syncCsv_.close();
    }
    video_.close();
}

void RecordingWriter::finish(const QJsonObject &meta)
{
    // 先 flush：把锚队列里还能凑出的组写完。收到 finish 之前的最后几个锚帧
    // 可能还在等「t 之后的帧」，直接关文件就等于把它们丢了。
    align_.flush();
    // 切片器收尾：最后一组不足一帧的尾巴丢掉（它没有对应的时间戳）
    rawSlicer_.end();
    closeAll();

    QJsonObject root = meta;
    root[QStringLiteral("framesSaved")] = groupsSaved_;

    // 时间基准：sync.csv 是唯一的逐帧时间记录，offsetMs 一律 = tsMs - t0
    QJsonObject timeBase;
    timeBase[QStringLiteral("t0Ms")] = double(cfg_.t0Ms);
    timeBase[QStringLiteral("offsetColumn")] = QStringLiteral("offsetMs = tsMs - t0Ms");
    root[QStringLiteral("timeBase")] = timeBase;

    // 对齐统计：这是最能解释「为什么文件比原始数据少了这么多帧」的地方
    QJsonObject alignInfo;
    alignInfo[QStringLiteral("anchor")] =
        QString::fromLatin1(SessionAligner::channelName(align_.anchor()));
    alignInfo[QStringLiteral("anchorSwitches")] = align_.anchorSwitches();
    alignInfo[QStringLiteral("units")] = groupsSaved_;
    alignInfo[QStringLiteral("droppedUnits")] = align_.droppedGroups();
    alignInfo[QStringLiteral("silentChannels")] = align_.silentChannels();
    alignInfo[QStringLiteral("rule")] = QStringLiteral(
        "只有四路都配上的一组才写盘：基准（帧率最低的那一路）每出一帧就是一个"
        "对齐单元，其余各路取时刻最近的那一帧；时间差超出「两路各自半帧 + 1 ms」"
        "说明那一刻没有真正对齐的帧，整组丢弃。因此四个数据文件的帧数严格相等，"
        "第 i 帧就是 sync.csv 第 i 行");
    static const SessionAligner::Channel kOrder[] = {
        SessionAligner::Video, SessionAligner::Depth,
        SessionAligner::Huawei, SessionAligner::Ti};
    QJsonObject periods;
    QJsonObject pushed;
    QJsonObject decimated;
    for (SessionAligner::Channel c : kOrder) {
        const QString name = QString::fromLatin1(SessionAligner::channelName(c));
        periods[name] = align_.periodMs(c);
        pushed[name] = align_.pushedFrames(c);
        decimated[name] = align_.droppedFrames(c);
    }
    alignInfo[QStringLiteral("periodMs")] = periods;
    alignInfo[QStringLiteral("sourceFrames")] = pushed;
    alignInfo[QStringLiteral("framesDecimated")] = decimated;
    root[QStringLiteral("align")] = alignInfo;

    // huawei.dat：只含被对齐选中的完整帧
    if (!rawFile_.fileName().isEmpty()) {
        root[QStringLiteral("huaweiFrames")] = huaweiFrames_;
        root[QStringLiteral("huaweiFileBytes")] = huaweiBytes_;
        root[QStringLiteral("huaweiSourceFrames")] = rawSlicer_.writtenFrames();
        root[QStringLiteral("rawTrimmedBytes")] = rawSlicer_.droppedBytes();
        root[QStringLiteral("rawTrimmedFrames")] = rawSlicer_.droppedFrames();
        root[QStringLiteral("rawBadPackets")] = rawSlicer_.badPackets();
        if (skippedBundles_ > 0) {
            root[QStringLiteral("droppedBundlesWithoutRawFrame")] = skippedBundles_;
        }
    }

    // 本次采集实际保存了哪些内容（关闭项明确标注，避免下游把"没这个文件"
    // 误判成"采集中途丢了"）
    QJsonObject saved;
    saved[QStringLiteral("video")] = cfg_.saveVideo && video_.frameCount() > 0;
    saved[QStringLiteral("radarRawBytes")] = !rawFile_.fileName().isEmpty();
    saved[QStringLiteral("pointCloud")] = cfg_.savePoints;
    saved[QStringLiteral("depthRaw")] = depthBytes_ > 0;
    saved[QStringLiteral("tiRaw")] = tiBytes_ > 0;
    root[QStringLiteral("saved")] = saved;

    QJsonObject syncInfo;
    syncInfo[QStringLiteral("file")] = QStringLiteral("sync.csv");
    syncInfo[QStringLiteral("rows")] = groupsSaved_;
    syncInfo[QStringLiteral("columns")] = QStringLiteral(
        "pairIdx = 对齐单元序号（= 四路数据文件里的帧号）；refModality = 基准模态；"
        "tsMs = 该单元的采集时刻；offsetMs = tsMs - t0Ms；"
        "*TsMs = 该路实际用的那一帧的采集时刻；*ErrMs = 该路时刻 - tsMs（正 = 更晚）；"
        "maxAbsErrMs = 最坏的时间差");
    root[QStringLiteral("sync")] = syncInfo;

    if (depthBytes_ > 0) {
        QJsonObject d;
        d[QStringLiteral("file")] = QStringLiteral("depth.raw");
        d[QStringLiteral("frames")] = groupsSaved_;
        d[QStringLiteral("bytes")] = depthBytes_;
        d[QStringLiteral("width")] = depthWidth_;
        d[QStringLiteral("height")] = depthHeight_;
        d[QStringLiteral("depthScale")] = depthScale_;
        d[QStringLiteral("format")] = QStringLiteral(
            "uint16 little-endian, row-major; 第 i 帧从字节偏移 i*width*height*2 开始; "
            "meters = value * depthScale");
        d[QStringLiteral("mapping")] = QStringLiteral(
            "第 i 帧 = sync.csv 第 i 行（depthTsMs 是它的采集时刻）");
        root[QStringLiteral("depth")] = d;
    }

    if (cfg_.savePoints) {
        QJsonObject cloudInfo;
        cloudInfo[QStringLiteral("file")] = QStringLiteral("points.jsonl");
        cloudInfo[QStringLiteral("format")] = QStringLiteral(
            "JSON Lines: one JSON object per line = one aligned frame's point cloud");
        root[QStringLiteral("pointCloud")] = cloudInfo;
    } else {
        root[QStringLiteral("pointCloud")] = QStringLiteral("disabled");
    }

    if (video_.frameCount() > 0) {
        QJsonObject v;
        v[QStringLiteral("file")] = QStringLiteral("video.avi");
        v[QStringLiteral("codec")] = QStringLiteral("MJPEG");
        v[QStringLiteral("frames")] = video_.frameCount();
        v[QStringLiteral("fps")] = video_.fps();
        v[QStringLiteral("width")] = video_.width();
        v[QStringLiteral("height")] = video_.height();
        v[QStringLiteral("mapping")] = QStringLiteral(
            "第 i 帧 = sync.csv 第 i 行；帧率等于基准模态的帧率（视频被抽稀过），"
            "播放时长与真实时间一致");
        root[QStringLiteral("video")] = v;
    }

    if (huaweiFrames_ > 0) {
        QJsonObject h;
        h[QStringLiteral("file")] = QStringLiteral("huawei.dat");
        h[QStringLiteral("frames")] = huaweiFrames_;
        h[QStringLiteral("bytes")] = huaweiBytes_;
        h[QStringLiteral("format")] = QStringLiteral(
            "整帧串口字节，帧边界对齐；第 i 帧从字节偏移 i*frameBytes 开始，"
            "frameBytes = chirpCount*(2*sampleCount+14)");
        h[QStringLiteral("mapping")] = QStringLiteral("第 i 帧 = sync.csv 第 i 行");
        root[QStringLiteral("huaweiRadar")] = h;
    }

    if (!cfg_.tiParams.isEmpty()) {
        QJsonObject t = cfg_.tiParams;
        t[QStringLiteral("file")] = QStringLiteral("ti.bin");
        t[QStringLiteral("frames")] = groupsSaved_;
        t[QStringLiteral("adcBytes")] = tiBytes_;
        t[QStringLiteral("sourceFrames")] = tiFramesIn_;
        t[QStringLiteral("gapFilledDropped")] = tiGapFrames_;
        t[QStringLiteral("sessionT0Ms")] = double(cfg_.t0Ms);
        t[QStringLiteral("firstOffsetMs")] = tiFirstTsMs_ > 0 ? double(tiFirstTsMs_ - cfg_.t0Ms) : 0.0;
        t[QStringLiteral("lastOffsetMs")] = tiLastTsMs_ > 0 ? double(tiLastTsMs_ - cfg_.t0Ms) : 0.0;
        t[QStringLiteral("format")] = QStringLiteral(
            "每帧定长原始 ADC，逐帧连续追加、无文件头；第 i 帧从字节偏移 "
            "i*frameBytes 开始");
        t[QStringLiteral("mapping")] = QStringLiteral(
            "第 i 帧 = sync.csv 第 i 行（tiTsMs 是它的采集时刻；丢包补零的坏帧已剔除）");
        root[QStringLiteral("tiRadar")] = t;

        // 同时落一份独立的 ti_metadata.json：TI 那一路的参数与实测指标单放一份，
        // 看波形配置不用翻整个会话的 metadata。
        QFile tiMeta(QDir(cfg_.dirPath).filePath(QStringLiteral("ti_metadata.json")));
        if (tiMeta.open(QIODevice::WriteOnly | QIODevice::Text | QIODevice::Truncate)) {
            tiMeta.write(QJsonDocument(t).toJson(QJsonDocument::Indented));
            tiMeta.close();
        }
    }

    QFile metaFile(QDir(cfg_.dirPath).filePath(QStringLiteral("metadata.json")));
    if (metaFile.open(QIODevice::WriteOnly | QIODevice::Text | QIODevice::Truncate)) {
        metaFile.write(QJsonDocument(root).toJson(QJsonDocument::Indented));
        metaFile.close();
    }

    emit finished(cfg_.dirPath, groupsSaved_);
}

// ---------- RecordingManager ----------

RecordingManager::RecordingManager(QObject *parent)
    : QObject(parent)
{
    qRegisterMetaType<RecordBundle>("RecordBundle");

    // 收尾定时器同样用精确定时：CoarseTimer 允许 5% 误差，10 s 的采集可能提前
    // 半秒就关窗口，少存几帧；长采集时误差按比例放大。
    expireTimer_.setSingleShot(true);
    expireTimer_.setTimerType(Qt::PreciseTimer);
    connect(&expireTimer_, &QTimer::timeout, this, [this]() { finalize(); });

    // 100 ms 轮询而不是"每秒一次"：QTimer 的默认 CoarseTimer 有 ±5% 抖动，
    // 而且每轮不会补偿累积误差。按 1000 ms 定时、再用「剩余 10 s / 9 s …」去
    // 推算，回调会越走越偏 —— 实测 5 s 的采集会报成「4 4 3 1」：同一秒重复、
    // 2 直接丢掉，最后一秒来不及显示就收尾了。
    // 改成高频轮询后由 onSecondTick 按剩余毫秒算秒数，只在秒数变化时上报，
    // 抖动只影响亚秒级时刻，不会再吞掉整秒。代价是每秒 10 次空回调，可忽略。
    ticker_.setInterval(100);
    ticker_.setTimerType(Qt::PreciseTimer);
    connect(&ticker_, &QTimer::timeout, this, &RecordingManager::onSecondTick);
}

RecordingManager::~RecordingManager()
{
    if (recording_) {
        finalize();
    }
}

bool RecordingManager::isRecording() const
{
    return recording_;
}

bool RecordingManager::start(int durationSec, const QStringList &metaNotes, bool savePoints)
{
    // 点云版的旧入口：视频与原始雷达数据都保存，只有点云跟着 CFAR 开关走
    RecordSaveOptions opt;
    opt.savePoints = savePoints;
    opt.saveVideo = true;
    opt.saveRadar = true;
    return start(durationSec, metaNotes, opt);
}

bool RecordingManager::start(int durationSec, const QStringList &metaNotes,
                             const RecordSaveOptions &options)
{
    if (recording_) {
        return false;
    }
    if (durationSec <= 0) {
        emit statusChanged(QStringLiteral("采集时长必须大于 0 秒"));
        return false;
    }
    // 四路全关就没东西可存。TI 那一路也算：会话模式下它由写线程统一起停，
    // 可以单独成为一次采集（四路自测就是这么跑的）。
    if (!options.saveVideo && !options.saveRadar && !options.saveDepth && tiParams_.isEmpty()) {
        emit statusChanged(QStringLiteral("采集内容为空：请至少勾选保存视频、深度或雷达数据"));
        return false;
    }

    const QDateTime now = QDateTime::currentDateTime();
    const QString stamp = now.toString(QStringLiteral("yyyy-MM-dd_HH-mm-ss"));
    // 采集产物放在包根（启动器给的 RADAR_APP_ROOT），不跟着 exe 掉进 bin/
    const QDir base(AppPaths::rootDir() + QStringLiteral("/captures"));
    dirPath_ = base.filePath(QStringLiteral("capture_%1").arg(stamp));
    metaNotes_ = metaNotes;
    options_ = options;
    savePoints_ = options.savePoints;

    // 录制窗口起点（四路共同时基 t0）必须在写线程开文件之前定下来：sync.csv 的
    // offsetMs 以它为基准，写线程一启动就可能写出第一组，事后再补 t0 会让开头
    // 几行的偏移算错。
    // 代价是建目录/开文件那几十毫秒也被算进采集时长 —— 这段时间里还没有任何
    // 数据落盘（accepting_ 在下面才置位），比"窗口起点晚于实际开始"更保守。
    durationSec_ = durationSec;
    startedAt_ = QDateTime::currentDateTime();
    windowStartMs_ = startedAt_.toMSecsSinceEpoch();
    expireAt_ = startedAt_.addSecs(durationSec);
    const qint64 t0Ms = windowStartMs_;

    // 写线程
    writer_ = new RecordingWriter();
    writer_->moveToThread(&writerThread_);
    connect(this, &RecordingManager::bundleReady,
            writer_, &RecordingWriter::saveBundle, Qt::QueuedConnection);
    // 串口原始字节同样投递到写线程落盘；主线程只转发、不碰磁盘。
    // 与 bundleReady 同源同接收者，Qt 保证按投递顺序处理。
    connect(this, &RecordingManager::rawBytesReady,
            writer_, &RecordingWriter::appendRaw, Qt::QueuedConnection);
    connect(this, &RecordingManager::cameraFrameReady,
            writer_, &RecordingWriter::saveCameraFrame, Qt::QueuedConnection);
    connect(this, &RecordingManager::depthFrameReady,
            writer_, &RecordingWriter::saveDepthFrame, Qt::QueuedConnection);
    // TI 帧也进这条线程：对齐要求四路一起提交，分两个线程就要做跨线程指令
    // 往返和回滚，代价远大于把 8 MB/s 的 TI 挪过来
    connect(this, &RecordingManager::tiFrameReady,
            writer_, &RecordingWriter::saveTiFrame, Qt::QueuedConnection);
    connect(this, &RecordingManager::writerFinishRequested,
            writer_, &RecordingWriter::finish, Qt::QueuedConnection);
    connect(writer_, &RecordingWriter::finished,
            this, &RecordingManager::onWriterFinished, Qt::QueuedConnection);
    connect(writer_, &RecordingWriter::firstFrameSaved,
            this, [this](qint64 epochMs, qint64 radarTsMs, bool withVideo) {
                firstFrameSavedMs_ = epochMs;
                emit firstFrameSaved(epochMs, radarTsMs, withVideo);
            }, Qt::QueuedConnection);
    connect(writer_, &RecordingWriter::ioError, this, [this](const QString &text) {
        emit statusChanged(QStringLiteral("[采集] 写入错误: %1").arg(text));
    });
    connect(&writerThread_, &QThread::finished, writer_, &QObject::deleteLater);
    // 四路帧都串行在这一个写线程里（配对 + 落盘），
    // 与解析、RD、TI 收包那几条链路完全分开（磁盘慢只影响落盘，不影响采集）
    writerThread_.setObjectName(QStringLiteral("record-writer"));
    writerThread_.start();
    // 跨线程调用 start（写线程事件循环已启动，阻塞等待返回值）
    RecordWriterConfig wcfg;
    wcfg.dirPath = dirPath_;
    wcfg.t0Ms = t0Ms;
    wcfg.savePoints = options_.savePoints;
    wcfg.saveVideo = options_.saveVideo;
    wcfg.saveRadar = options_.saveRadar;
    wcfg.saveDepth = options_.saveDepth;
    wcfg.videoFromCameraFrames = options_.videoFromCameraFrames;
    wcfg.tiParams = tiParams_;
    bool writerOk = false;
    QMetaObject::invokeMethod(
        writer_,
        [this, &writerOk, wcfg]() { writerOk = writer_->start(wcfg); },
        Qt::BlockingQueuedConnection);
    if (!writerOk) {
        // start 在主线程直接调（写线程还没喂过事件，无竞争）；
        // 失败则不进入采集状态
        writerThread_.quit();
        writerThread_.wait();
        writer_ = nullptr;
        return false;
    }

    // 串口原始字节由写线程建文件（见 RecordingWriter::start），这里只清计数
    rawBytes_.store(0, std::memory_order_relaxed);

    pendingCloudByTs_.clear();
    bundlesSent_ = 0;
    rawStarted_.store(false, std::memory_order_relaxed);
    firstFrameSavedMs_ = 0;
    droppedBeforeWindow_ = 0;
    firstBundleChecked_ = false;
    droppedStraddle_ = 0;
    recording_ = true;
    accepting_.store(true, std::memory_order_release);

    expireTimer_.start(qMax(1, durationSec) * 1000);
    ticker_.start();

    emit statusChanged(QStringLiteral("[采集] 开始：时长 %1 s，目录 %2")
                           .arg(durationSec)
                           .arg(QDir::toNativeSeparators(dirPath_)));
    emit statusChanged(QStringLiteral("[采集][时序] 录制窗口起点 t=%1")
                           .arg(startedAt_.toMSecsSinceEpoch()));
    // 开始瞬间先发一次，UI 立即显示总时长、语音立即报「开始采集」
    // （同时记下来，免得 100 ms 后的第一次轮询又把这同一个秒数报一遍）
    lastTickSec_ = durationSec_;
    emit countdownTick(durationSec, durationSec_);
    return true;
}

void RecordingManager::stop()
{
    if (recording_) {
        finalize();
    }
}

void RecordingManager::onRawSerial(const QByteArray &data)
{
    // 串口线程直接调用本函数（见头文件里的说明）：除了这两个原子量，
    // 这里不碰任何主线程状态，也不做文件 IO。
    if (data.isEmpty() || !accepting_.load(std::memory_order_acquire)) {
        return;
    }
    // 第一条原始字节到达 = 串口链路在录制窗口内确实在推数据（与帧落盘相互印证）
    bool expected = false;
    if (rawStarted_.compare_exchange_strong(expected, true)) {
        // 这里已经跨线程，不能用 startedAt_（QDateTime，主线程在写）；
        // 用开始就定好、之后只读的 windowStartMs_ 算偏移
        emit statusChanged(
            QStringLiteral("[采集][时序] 收到首条原始数据 %1 字节，距开录 %2 ms")
                .arg(data.size())
                .arg(QDateTime::currentMSecsSinceEpoch() - windowStartMs_));
    }
    // 只累加计数并转交写线程：这里原来直接 QFile::write，数据一上 8 MB/s
    // 主线程每秒就要做上千次写系统调用，界面立刻发顿。
    rawBytes_.fetch_add(data.size(), std::memory_order_relaxed);
    emit rawBytesReady(data);
}

void RecordingManager::pruneStalePending()
{
    // 清掉明显配不上对的陈旧项（正常配对延迟 < 1s；10s 兜底防泄漏）
    const qint64 cutoff = QDateTime::currentMSecsSinceEpoch() - kPairTimeoutMs;
    for (auto it = pendingCloudByTs_.begin(); it != pendingCloudByTs_.end();) {
        if (it.key() < cutoff) {
            it = pendingCloudByTs_.erase(it);
        } else {
            ++it;
        }
    }
}

void RecordingManager::onPointCloudReady(const PointCloudFrame &frame)
{
    if (!recording_) {
        return;
    }
    const qint64 ts = frame.timestamp.toMSecsSinceEpoch();
    pendingCloudByTs_.insert(ts, frame);
    if (pendingCloudByTs_.size() > 8) {
        pruneStalePending();
    }
}

bool RecordingManager::firstFrameStraddles(int chirps, int samples, qint64 frameTsMs)
{
    if (firstBundleChecked_) {
        return false;
    }
    firstBundleChecked_ = true;

    const qint64 need = frameWireBytes(chirps, samples);
    if (need <= 0) {
        return false; // 帧长未知（没有点云配对的完整版路径），不冒险
    }
    const qint64 have = rawBytes_.load(std::memory_order_relaxed);
    if (have >= need) {
        return false;
    }

    // 录制起点几乎必然落在某一帧的传输中途：这一帧的前半段字节在窗口开始之前
    // 就已经进了串口，不会被写进 huawei.dat。真机上实测（22:09:26 那次）：
    // 首行 camOffsetMs=+13 ms 看着完全正常，但它在 raw 里只找到 828/3072 个
    // chirp —— 拿 csv 的第 0 行去 raw 里取数据是取不到的，回放会比 csv 少一帧。
    // 它的数据本来就不完整，留着只会误导下游，直接丢。
    ++droppedStraddle_;
    emit statusChanged(QStringLiteral("[采集][时序] 丢弃首帧：它开始于录制窗口之前"
                                      "（窗口内只收到 %1 / %2 字节，raw 里凑不齐这一帧）"
                                      "，该帧雷达时刻 %3")
                           .arg(have)
                           .arg(need)
                           .arg(frameTsMs));
    return true;
}

void RecordingManager::onRadarFrameProcessed(int pointCount, qint64 frameTsMs,
                                             const QByteArray &camJpeg,
                                             int camWidth, int camHeight,
                                             bool hasCam, qint64 camOffsetMs)
{
    if (!recording_) {
        return;
    }
    if (frameTsMs < windowStartMs_) {
        // 点击瞬间已经在串口管线里的那一帧：它的采集时刻早于录制窗口。
        // 写进去只会得到一个"窗口外"的首行，而且那时摄像头还没进录制模式，
        // 视频第一帧必然比它晚一整帧以上 —— 正是首帧对齐偏差超理论值的原因。
        ++droppedBeforeWindow_;
        return;
    }

    RecordBundle bundle;
    bundle.index = bundlesSent_;
    bundle.radarTsMs = frameTsMs;
    bundle.camJpeg = camJpeg;
    bundle.camWidth = camWidth;
    bundle.camHeight = camHeight;
    bundle.hasCam = hasCam;
    bundle.camOffsetMs = camOffsetMs;
    bundle.pointCount = pointCount;

    // 配对点云（pointCloudReady 携带完整 points/sequence/chirp）
    const auto it = pendingCloudByTs_.find(frameTsMs);
    if (it != pendingCloudByTs_.end()) {
        bundle.sequence = it->sequence;
        bundle.chirpCount = it->chirpCount;
        bundle.sampleCount = it->sampleCount;
        bundle.points = it->points;
        pendingCloudByTs_.erase(it);
    }

    // 首帧裁剪要等配对之后才知道帧长（完整版只在点云里带 chirpCount）
    if (firstFrameStraddles(bundle.chirpCount, bundle.sampleCount, frameTsMs)) {
        return;
    }

    ++bundlesSent_;
    emit bundleReady(bundle);

    // 已经收到的时间超过窗口，提前收尾（数据流可能比定时器快）
    if (QDateTime::currentDateTime() >= expireAt_) {
        finalize();
    }
}

void RecordingManager::onCameraFrame(qint64 tsMs, const QByteArray &jpeg, const QSize &size)
{
    if (!recording_ || jpeg.isEmpty() || !options_.saveVideo
        || !options_.videoFromCameraFrames) {
        return;
    }
    emit cameraFrameReady(tsMs, jpeg, size);
}

void RecordingManager::onDepthFrame(qint64 rgbTsMs, qint64 depthTsMs,
                                    int width, int height, double depthScale,
                                    const QByteArray &z16)
{
    if (!recording_ || !options_.saveDepth || z16.isEmpty()) {
        return;
    }
    // 由调用方保证：与 onCameraFrame 在同一个 RGB 帧回调里、且先于/后于
    // 它的顺序固定。两个信号都投到同一个写线程，FIFO 即帧序。
    emit depthFrameReady(rgbTsMs, depthTsMs, width, height, depthScale, z16);
}

void RecordingManager::onTiFrame(const QByteArray &frame, qint64 tsMs,
                                 int packetsInFrame, bool gapFilled)
{
    // 由 Iwr6843Recorder 在会话模式下直接调用（UDP 收包线程），所以在进入线程
    // 之前只做一次原子判断，真正参与对齐与写盘发生在本管理器的写线程里。
    if (!accepting_.load(std::memory_order_relaxed) || !writer_ || frame.isEmpty()
        || tsMs < windowStartMs_) {
        return;
    }
    emit tiFrameReady(frame, tsMs, packetsInFrame, gapFilled);
}

void RecordingManager::onRadarFrame(int chirpCount, int sampleCount, qint64 frameTsMs,
                                    const QByteArray &camJpeg, int camWidth, int camHeight,
                                    bool hasCam, qint64 camOffsetMs)
{
    if (!recording_) {
        return;
    }
    if (frameTsMs < windowStartMs_) {
        // 同 onRadarFrameProcessed：窗口起点之前收齐的帧不计入（见那里的注释）
        ++droppedBeforeWindow_;
        return;
    }
    if (firstFrameStraddles(chirpCount, sampleCount, frameTsMs)) {
        return;
    }

    RecordBundle bundle;
    bundle.index = bundlesSent_;
    bundle.sequence = bundlesSent_; // 无点云时序号按到达顺序本地生成
    bundle.radarTsMs = frameTsMs;
    bundle.camJpeg = camJpeg;
    bundle.camWidth = camWidth;
    bundle.camHeight = camHeight;
    bundle.hasCam = hasCam;
    bundle.camOffsetMs = camOffsetMs;
    bundle.pointCount = 0;
    bundle.chirpCount = chirpCount;
    bundle.sampleCount = sampleCount;

    ++bundlesSent_;
    emit bundleReady(bundle);

    if (QDateTime::currentDateTime() >= expireAt_) {
        finalize();
    }
}

void RecordingManager::onSecondTick()
{
    if (!recording_) {
        return;
    }
    const qint64 remainMs = QDateTime::currentDateTime().msecsTo(expireAt_);
    // 向上取整：剩 1.001 s 时「第 2 秒」还没走完，仍显示 2；截断会提前跳成 1。
    // 轮询周期 100 ms，取整不会被定时器抖动放大成跳号。
    const int remainSec = int(qMax<qint64>(0, (remainMs + 999) / 1000));
    if (remainSec == lastTickSec_) {
        return; // 同一秒内不重复刷日志、不重复发信号
    }
    lastTickSec_ = remainSec;

    const double rawMB = rawBytes_.load(std::memory_order_relaxed) / (1024.0 * 1024.0);
    emit statusChanged(QStringLiteral("[采集] 剩余 %1 s | 已存 %2 帧 | 原始 %3 MB")
                           .arg(remainSec)
                           .arg(bundlesSent_)
                           .arg(rawMB, 0, 'f', 2));
    // 倒计时播报由 UI 侧决定这一秒念不念（最后 5 秒逐秒、长采集每 10 秒）
    emit countdownTick(remainSec, durationSec_);
}

void RecordingManager::finalize()
{
    if (!recording_) {
        return;
    }
    recording_ = false;
    // 先关门再收尾：串口线程可能正在这一瞬间投递，accepting_ 关掉后
    // 它就不再往里塞（已经投出去的那几条仍会被写线程按 FIFO 写完）
    accepting_.store(false, std::memory_order_release);
    expireTimer_.stop();
    ticker_.stop();

    const double actualSec = startedAt_.msecsTo(QDateTime::currentDateTime()) / 1000.0;

    QJsonObject meta;
    meta[QStringLiteral("startTime")] = startedAt_.toString(Qt::ISODateWithMs);
    meta[QStringLiteral("actualDurationSec")] = actualSec;
    // 采集时序：点击 → 录制窗口打开（startTime）→ 首帧落盘。
    // 这三段合起来回答"点下按钮后多久才真正开始采到数据"。
    {
        const qint64 startMs = startedAt_.toMSecsSinceEpoch();
        meta[QStringLiteral("clickTimeMs")] = clickAtMs_;
        meta[QStringLiteral("captureStartMs")] = startMs;
        if (clickAtMs_ > 0) {
            meta[QStringLiteral("clickToStartMs")] = startMs - clickAtMs_;
        }
        if (firstFrameSavedMs_ > 0) {
            meta[QStringLiteral("firstFrameSavedMs")] = firstFrameSavedMs_;
            meta[QStringLiteral("startToFirstFrameMs")] = firstFrameSavedMs_ - startMs;
            if (clickAtMs_ > 0) {
                meta[QStringLiteral("clickToFirstFrameMs")] = firstFrameSavedMs_ - clickAtMs_;
            }
        }
    }
    meta[QStringLiteral("rawSerialBytes")] = rawBytes_.load(std::memory_order_relaxed);
    meta[QStringLiteral("rawSerialFile")] = QStringLiteral("huawei.dat");
    // 窗口起点之前收齐的帧（点击瞬间还在串口管线里的那一帧）不计入时间戳表，
    // 否则首行就是"采集窗口之外"的数据，且必然配不到视频
    if (droppedBeforeWindow_ > 0) {
        meta[QStringLiteral("droppedBeforeWindow")] = droppedBeforeWindow_;
    }
    // 录制起点落在某帧传输中途 → 那一帧的字节不全在 huawei.dat 里，已丢弃。
    // 正常情况下每次采集都是 1（录制起点不可能正好落在帧边界上）。
    if (droppedStraddle_ > 0) {
        meta[QStringLiteral("droppedStraddleFrame")] = droppedStraddle_;
    }
    QStringList notes = metaNotes_;
    notes.append(QStringLiteral("四路都只存对齐之后的结果：video.avi / depth.raw / "
                                "huawei.dat / ti.bin 的帧数严格相等，第 i 帧就是第 i 个对齐单元"));
    notes.append(QStringLiteral("sync.csv 是唯一的时间记录：一行 = 一个对齐单元，"
                                "tsMs 是该单元的采集时刻，offsetMs = tsMs - session.json 的 t0Ms，"
                                "*TsMs 为该路实际用掉那一帧的时刻，*ErrMs 为该路时刻减 tsMs"
                                "（正 = 更晚），maxAbsErrMs 是最坏的时间差"));
    notes.append(QStringLiteral("对齐规则：以实测帧率最低的那一路为基准，它每出一帧就是一个"
                                "对齐单元，其余各路取时刻最近的那一帧；只有四路都配上的组才写盘，"
                                "没配上的帧直接丢弃 —— 丢弃了多少见 metadata.json 的 "
                                "align.framesDecimated（各路原始帧数见 align.sourceFrames）"));
    if (options_.saveRadar) {
        notes.append(QStringLiteral("huawei.dat 只含完整帧：帧首/帧尾落在录制窗口之外的残帧"
                                    "已在落盘前剔除，剔除量见 rawTrimmedBytes / rawTrimmedFrames；"
                                    "文件从帧边界开始、到帧边界结束"));
        notes.append(QStringLiteral("录制起点所在的那一帧（串口字节不全在窗口内，凑不齐 3072 chirp）"
                                    "不参与对齐，丢弃数见 droppedStraddleFrame"));
    }
    if (options_.saveDepth) {
        notes.append(QStringLiteral("depth.raw 为 RealSense 原始深度序列："
                                    "uint16 小端、行主序、逐帧连续追加，米 = 像素值 × depthScale，"
                                    "第 i 帧从字节偏移 i*width*height*2 开始"));
    }
    if (savePoints_) {
        notes.append(QStringLiteral("points.jsonl 一行对应一个对齐单元的点云；"
                                    "video.avi 为摄像头原始分辨率的 MJPEG 视频"));
    } else {
        QStringList kept;
        if (options_.saveVideo) {
            kept.append(QStringLiteral("video.avi"));
        }
        if (options_.saveRadar) {
            kept.append(QStringLiteral("huawei.dat"));
        }
        if (options_.saveDepth) {
            kept.append(QStringLiteral("depth.raw"));
        }
        if (!tiParams_.isEmpty()) {
            kept.append(QStringLiteral("ti.bin"));
        }
        notes.append(QStringLiteral("本次未开启点云：无 points.jsonl，只保留 %1")
                         .arg(kept.join(QStringLiteral(" 与 "))));
    }
    meta[QStringLiteral("notes")] = QJsonArray::fromStringList(notes);

    // 让写线程收尾（排队）；实际原始字节数此时已知，一并写入 metadata
    emit writerFinishRequested(meta);
    pendingCloudByTs_.clear();
}

void RecordingManager::onWriterFinished(const QString &dirPath, int framesSaved)
{
    writerThread_.quit();
    writerThread_.wait();
    writer_ = nullptr;

    emit recordingFinished(dirPath, framesSaved, rawBytes_.load(std::memory_order_relaxed));
}
