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

bool RecordingWriter::start(const QString &dirPath, bool savePoints, bool saveVideo, bool saveRadar,
                            bool videoFromCameraFrames)
{
    dirPath_ = dirPath;
    savePoints_ = savePoints;
    saveVideo_ = saveVideo;
    videoFromCameraFrames_ = videoFromCameraFrames;
    framesSaved_ = 0;
    rawFlushMb_ = 0;
    skippedBundles_ = 0;
    firstFrameAnnounced_ = false;
    videoIdxByCamTs_.clear();
    video_.close(); // 上一次采集残留（正常为已关闭状态）
    rawFile_.close();
    depthFile_.close();
    depthCsv_.close();
    depthFrames_ = 0;
    depthBytes_ = 0;
    depthWidth_ = 0;
    depthHeight_ = 0;
    depthScale_ = 0.0;
    maxDepthOffsetMs_ = 0;

    QDir dir(dirPath_);
    if (!dir.mkpath(QStringLiteral("."))) {
        emit ioError(QStringLiteral("无法创建采集目录: %1").arg(dirPath_));
        return false;
    }

    // 串口原始字节：整个采集窗口内先按帧切好，只把完整帧写进 raw_serial.dat。
    // 录制起止几乎必然落在某帧传输中途，那一帧的头/尾字节在窗口外，写进文件
    // 既是一个不可用的残帧，又会让「csv 第 i 行 ↔ raw 第 i 帧」整体错位。
    // 由本线程持盘，主线程只负责转发，不碰磁盘。
    if (saveRadar) {
        rawFile_.setFileName(dir.filePath(QStringLiteral("raw_serial.dat")));
        if (!rawFile_.open(QIODevice::WriteOnly)) {
            emit ioError(QStringLiteral("无法创建 raw_serial.dat: %1").arg(rawFile_.errorString()));
            return false;
        }
        rawSlicer_.begin([this](const char *data, std::size_t size) {
            return rawFile_.isOpen()
                && rawFile_.write(data, qint64(size)) == qint64(size);
        });
    } else {
        rawFile_.setFileName(QString());
        rawSlicer_.begin({}); // 不保存原始数据时切片器不接收数据
    }

    framesCsv_.setFileName(dir.filePath(QStringLiteral("frames.csv")));
    if (!framesCsv_.open(QIODevice::WriteOnly | QIODevice::Text)) {
        emit ioError(QStringLiteral("无法创建 frames.csv: %1").arg(framesCsv_.errorString()));
        return false;
    }
    framesCsv_.write("index,sequence,radarTsMs,camTsMs,camOffsetMs,camFrameIdx,"
                     "pointCount,chirpCount,sampleCount\n");

    // CFAR/点云关闭时不建 points.jsonl：没有点云可言，空文件只会让
    // 下游误以为"采集到了 0 个点"，不如干脆不产出。
    if (!savePoints_) {
        pointsJsonl_.setFileName(QString());
        return true;
    }
    pointsJsonl_.setFileName(dir.filePath(QStringLiteral("points.jsonl")));
    if (!pointsJsonl_.open(QIODevice::WriteOnly | QIODevice::Text)) {
        emit ioError(QStringLiteral("无法创建 points.jsonl: %1").arg(pointsJsonl_.errorString()));
        return false;
    }
    return true;
}

void RecordingWriter::appendRaw(const QByteArray &data)
{
    if (data.isEmpty() || !rawFile_.isOpen()) {
        return;
    }
    rawSlicer_.append(data.constData(), std::size_t(data.size()));
    if (rawSlicer_.failedWrites() == 1) {
        emit ioError(QStringLiteral("raw_serial.dat 写入失败，后续帧仍会尝试写入"));
    }
    // 每跨过 1 MB 边界 flush 一次，崩溃时最多丢尾部 1 MB
    const int mb = int(rawSlicer_.written() >> 20);
    if (mb != rawFlushMb_) {
        rawFlushMb_ = mb;
        rawFile_.flush();
    }
}

void RecordingWriter::saveCameraFrame(qint64 tsMs, const QByteArray &jpeg, const QSize &size)
{
    if (!saveVideo_ || !videoFromCameraFrames_ || jpeg.isEmpty()
        || size.width() <= 0 || size.height() <= 0) {
        return;
    }
    QDir dir(dirPath_);
    if (!video_.isOpen()
        && !video_.open(dir.filePath(QStringLiteral("camera.avi")), size.width(), size.height())) {
        emit ioError(QStringLiteral("无法创建 camera.avi"));
        return;
    }
    if (!video_.isOpen()) {
        return;
    }
    const int idx = video_.addFrame(jpeg, tsMs);
    if (idx >= 0) {
        videoIdxByCamTs_.insert(tsMs, idx);
        // 只保留最近几秒的映射：雷达帧落盘只可能用到最近的时间戳
        if ((idx & 0xFF) == 0) {
            const qint64 cutoff = tsMs - 5000;
            for (auto it = videoIdxByCamTs_.begin(); it != videoIdxByCamTs_.end();) {
                if (it.key() < cutoff) {
                    it = videoIdxByCamTs_.erase(it);
                } else {
                    ++it;
                }
            }
        }
    }
}

void RecordingWriter::saveDepthFrame(qint64 rgbTsMs, qint64 depthTsMs,
                                     int width, int height, double depthScale,
                                     const QByteArray &z16)
{
    const qint64 expect = qint64(width) * height * 2;
    if (width <= 0 || height <= 0 || expect <= 0 || z16.size() != expect) {
        return;
    }

    // frameIdx = camera.avi 的帧序号。saveCameraFrame 与本函数由主线程成对
    // 发出、投递到同一个写线程，FIFO 保证此刻 AVI 已经写完这一帧。
    // 万一 JPEG 写失败（AVI 没加帧），深度也不写，宁可少一行也不能让
    // 「按视频帧号取深度」整体错位。
    int frameIdx = depthFrames_;
    if (saveVideo_ && videoFromCameraFrames_) {
        const int aviIdx = video_.frameCount() - 1;
        if (aviIdx < 0 || aviIdx < frameIdx) {
            return;
        }
        frameIdx = aviIdx;
    }

    if (!depthFile_.isOpen()) {
        const QDir dir(dirPath_);
        depthFile_.setFileName(dir.filePath(QStringLiteral("depth_u16.raw")));
        depthCsv_.setFileName(dir.filePath(QStringLiteral("depth_frames.csv")));
        if (!depthFile_.open(QIODevice::WriteOnly)
            || !depthCsv_.open(QIODevice::WriteOnly | QIODevice::Text)) {
            emit ioError(QStringLiteral("无法创建深度序列文件: %1 / %2")
                             .arg(depthFile_.errorString(), depthCsv_.errorString()));
            depthFile_.close();
            depthCsv_.close();
            return;
        }
        depthCsv_.write("frameIdx,rgbTsMs,depthTsMs,depthOffsetMs,width,height,"
                        "depthScale,byteOffset,z16Bytes\n");
    }

    const qint64 byteOffset = depthBytes_;
    if (depthFile_.write(z16) != z16.size()) {
        emit ioError(QStringLiteral("depth_u16.raw 写入失败"));
        return;
    }
    const qint64 offsetMs = depthTsMs - rgbTsMs;
    maxDepthOffsetMs_ = qMax(maxDepthOffsetMs_, qAbs(offsetMs));
    depthBytes_ += z16.size();
    ++depthFrames_;
    depthWidth_ = width;
    depthHeight_ = height;
    depthScale_ = depthScale;

    const QByteArray line = QStringLiteral("%1,%2,%3,%4,%5,%6,%7,%8,%9\n")
                                .arg(frameIdx)
                                .arg(rgbTsMs)
                                .arg(depthTsMs)
                                .arg(offsetMs)
                                .arg(width)
                                .arg(height)
                                .arg(depthScale, 0, 'g', 6)
                                .arg(byteOffset)
                                .arg(z16.size())
                                .toUtf8();
    depthCsv_.write(line);
    // 深度 640x480@30 ≈ 18 MB/s，每 4 MB flush 一次（约 7 帧）
    if ((byteOffset >> 22) != (depthBytes_ >> 22)) {
        depthFile_.flush();
    }
}

void RecordingWriter::saveBundle(const RecordBundle &b)
{
    if (!framesCsv_.isOpen()) {
        return;
    }
    // raw 里没有对应完整帧的雷达帧一律不记 csv（也不写点云/视频）。
    // 串口字节是同步转发、解析结果要跨两个工作线程才回来，起始那一帧可能
    // 已经在解析管线里收齐、但它的字节只有一半落在录制窗口内。写一行没有
    // 数据支撑的 csv 会让后面所有帧按行号取数时错开一格。
    if (!rawFile_.fileName().isEmpty()
        && rawSlicer_.writtenFrames() <= framesSaved_) {
        ++skippedBundles_;
        return;
    }

    QDir dir(dirPath_);

    // 视频帧 -> camera.avi（首帧打开文件并定分辨率）
    QString camFrameIdx;
    if (saveVideo_ && videoFromCameraFrames_) {
        // 相机帧流模式：视频已经在 saveCameraFrame 里按 30fps 写满了，
        // 这里只负责把雷达帧指向那个视频帧序号。
        // camOffsetMs 是 frameNearest 给的「相机帧时刻 - 雷达帧时刻」，
        // 正常情况下 radarTs+offset 就是相机帧时间戳，能精确命中；万一
        // 时间戳来自不同快照（旧版 csv、测试数据），退化成找最近的一帧。
        const qint64 camTs = b.radarTsMs + b.camOffsetMs;
        int idx = videoIdxByCamTs_.value(camTs, -1);
        if (idx < 0 && !videoIdxByCamTs_.isEmpty()) {
            qint64 bestDiff = 40; // 超过半帧（30fps≈17ms）就不算匹配
            for (auto it = videoIdxByCamTs_.cbegin(); it != videoIdxByCamTs_.cend(); ++it) {
                const qint64 diff = qAbs(it.key() - camTs);
                if (diff < bestDiff) {
                    bestDiff = diff;
                    idx = it.value();
                }
            }
        }
        if (idx >= 0) {
            camFrameIdx = QString::number(idx);
        }
    } else if (saveVideo_ && b.hasCam && !b.camJpeg.isEmpty()) {
        if (!video_.isOpen()
            && !video_.open(dir.filePath(QStringLiteral("camera.avi")),
                            b.camWidth, b.camHeight)) {
            emit ioError(QStringLiteral("无法创建 camera.avi"));
        }
        if (video_.isOpen()) {
            const int idx = video_.addFrame(b.camJpeg, b.radarTsMs + b.camOffsetMs);
            if (idx >= 0) {
                camFrameIdx = QString::number(idx);
            }
        }
    }

    // 点云 JSON Lines：一行 = 一帧的点云
    if (pointsJsonl_.isOpen()) {
        QJsonObject line;
        line[QStringLiteral("index")] = b.index;
        line[QStringLiteral("sequence")] = qint64(b.sequence);
        line[QStringLiteral("radarTsMs")] = b.radarTsMs;
        line[QStringLiteral("pointCount")] = b.pointCount;
        line[QStringLiteral("chirpCount")] = b.chirpCount;
        line[QStringLiteral("sampleCount")] = b.sampleCount;
        QJsonArray pts;
        for (const PointCloudPoint &p : b.points) {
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

    // camTsMs / camOffsetMs 只要"这帧配到了相机帧"就写（对齐信息独立成立），
    // camFrameIdx 则取决于该帧是否真的进了 video——相机帧流模式下偶发查不到
    // 映射时，前两列仍然有效，不至于把整行对齐信息一起丢空。
    const bool hasCamRow = b.hasCam || !camFrameIdx.isEmpty();
    framesCsv_.write(QStringLiteral("%1,%2,%3,%4,%5,%6,%7,%8,%9\n")
                         .arg(b.index)
                         .arg(b.sequence)
                         .arg(b.radarTsMs)
                         .arg(hasCamRow ? QString::number(b.radarTsMs + b.camOffsetMs)
                                        : QString())
                         .arg(hasCamRow ? QString::number(b.camOffsetMs) : QString())
                         .arg(camFrameIdx)
                         .arg(b.pointCount)
                         .arg(b.chirpCount)
                         .arg(b.sampleCount)
                         .toUtf8());
    ++framesSaved_;
    if (!firstFrameAnnounced_) {
        firstFrameAnnounced_ = true;
        emit firstFrameSaved(QDateTime::currentMSecsSinceEpoch(), b.radarTsMs, hasCamRow);
    }
}

void RecordingWriter::finish(const QJsonObject &meta)
{
    // 原始字节先落盘再关：finish 由主线程以 BlockingQueuedConnection 投递，
    // 排在本批 appendRaw 之后，顺序有保证。收尾时切片器把最后一组的尾巴丢掉
    // （它不可能在 frames.csv 里有对应行），所以文件一定停在帧边界上。
    rawSlicer_.end();
    // 停止采集那一刻，串口字节已经到齐、解析结果却还在管线里排队：raw 里会
    // 多出一两个「完整但没有 csv 行」的帧。把它们整帧截掉（文件仍停在帧边界），
    // 保证 frames.csv 行数 == raw 完整帧数，宁可少存一帧也不制造错位。
    if (!rawFile_.fileName().isEmpty()
        && rawSlicer_.writtenFrames() > framesSaved_) {
        const qint64 keepBytes = rawSlicer_.keepFrames(framesSaved_);
        if (rawFile_.isOpen() && !rawFile_.resize(keepBytes)) {
            emit ioError(QStringLiteral("raw_serial.dat 收尾截断失败，"
                                        "文件可能比 frames.csv 多出整帧"));
        }
    }
    if (rawFile_.isOpen()) {
        rawFile_.flush();
        rawFile_.close();
    }
    framesCsv_.close();
    pointsJsonl_.close();
    video_.close();
    if (depthFile_.isOpen()) {
        depthFile_.flush();
        depthFile_.close();
    }
    if (depthCsv_.isOpen()) {
        depthCsv_.flush();
        depthCsv_.close();
    }

    QJsonObject root = meta;
    root[QStringLiteral("framesSaved")] = framesSaved_;

    // raw_serial.dat 只含完整帧。记录整帧切片的结果，方便解释
    // 「串口明明收到 N 字节，文件却小了一点」以及复核 csv ↔ raw 一一对应。
    if (!rawFile_.fileName().isEmpty()) {
        root[QStringLiteral("rawSerialFrames")] = rawSlicer_.writtenFrames();
        root[QStringLiteral("rawSerialFileBytes")] = rawSlicer_.written();
        root[QStringLiteral("rawTrimmedBytes")] = rawSlicer_.droppedBytes();
        root[QStringLiteral("rawTrimmedFrames")] = rawSlicer_.droppedFrames();
        root[QStringLiteral("rawBadPackets")] = rawSlicer_.badPackets();
        if (skippedBundles_ > 0) {
            root[QStringLiteral("droppedBundlesWithoutRawFrame")] = skippedBundles_;
        }
        if (rawSlicer_.failedWrites() > 0) {
            root[QStringLiteral("rawWriteFailures")] = rawSlicer_.failedWrites();
        }
    }

    // 本次采集实际保存了哪些内容（关闭项明确标注，避免下游把"没这个文件"
    // 误判成"采集中途丢了"）
    QJsonObject saved;
    saved[QStringLiteral("video")] = saveVideo_;
    saved[QStringLiteral("radarRawBytes")] = rawFile_.fileName().isEmpty() ? false : true;
    saved[QStringLiteral("pointCloud")] = savePoints_;
    saved[QStringLiteral("depthRaw")] = depthFrames_ > 0;
    root[QStringLiteral("saved")] = saved;

    if (depthFrames_ > 0) {
        QJsonObject d;
        d[QStringLiteral("file")] = QStringLiteral("depth_u16.raw");
        d[QStringLiteral("index")] = QStringLiteral("depth_frames.csv");
        d[QStringLiteral("frames")] = depthFrames_;
        d[QStringLiteral("bytes")] = depthBytes_;
        d[QStringLiteral("width")] = depthWidth_;
        d[QStringLiteral("height")] = depthHeight_;
        d[QStringLiteral("depthScale")] = depthScale_;
        d[QStringLiteral("maxRgbDepthOffsetMs")] = maxDepthOffsetMs_;
        d[QStringLiteral("format")] = QStringLiteral(
            "uint16 little-endian, row-major, frame N starts at byteOffset; "
            "meters = value * depthScale");
        d[QStringLiteral("frameMapping")] = QStringLiteral(
            "depth_frames.csv 的 frameIdx = camera.avi 的帧序号；"
            "RGB 与深度来自同一次 pipeline frameset，各自时间戳记在 csv");
        root[QStringLiteral("depth")] = d;
    }

    // 点云格式说明（只有本次真的写了 points.jsonl 才写这段）
    if (savePoints_) {
        QJsonObject cloudInfo;
        cloudInfo[QStringLiteral("file")] = QStringLiteral("points.jsonl");
        cloudInfo[QStringLiteral("format")] = QStringLiteral(
            "JSON Lines: one JSON object per line = one frame's point cloud");
        root[QStringLiteral("pointCloud")] = cloudInfo;
    } else {
        root[QStringLiteral("pointCloud")] = QStringLiteral("disabled");
    }

    // 视频信息（无帧则不写字段）
    if (video_.frameCount() > 0) {
        QJsonObject v;
        v[QStringLiteral("file")] = QStringLiteral("camera.avi");
        v[QStringLiteral("codec")] = QStringLiteral("MJPEG");
        v[QStringLiteral("frames")] = video_.frameCount();
        v[QStringLiteral("fps")] = video_.fps();
        v[QStringLiteral("width")] = video_.width();
        v[QStringLiteral("height")] = video_.height();
        v[QStringLiteral("frameMapping")] = QStringLiteral(
            "frames.csv 的 camFrameIdx 列 = 该雷达帧对应 video 中的帧序号");
        root[QStringLiteral("video")] = v;
    }

    QFile metaFile(QDir(dirPath_).filePath(QStringLiteral("metadata.json")));
    if (metaFile.open(QIODevice::WriteOnly | QIODevice::Text)) {
        metaFile.write(QJsonDocument(root).toJson(QJsonDocument::Indented));
        metaFile.close();
    }

    emit finished(dirPath_, framesSaved_);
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
    if (!options.saveVideo && !options.saveRadar) {
        // 两个都不存就只剩一个空的 frames.csv，没有意义，直接拒绝
        emit statusChanged(QStringLiteral("采集内容为空：请至少勾选保存视频或保存雷达数据"));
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
    // 华为帧索引 / 原始字节 / 视频 / 深度都串行在这一个写线程里，
    // 与解析、RD、TI 那三条链路完全分开（磁盘慢只影响落盘，不影响采集）
    writerThread_.setObjectName(QStringLiteral("record-writer"));
    writerThread_.start();
    // 跨线程调用 start（写线程事件循环已启动，阻塞等待返回值）
    bool writerOk = false;
    QMetaObject::invokeMethod(writer_, "start", Qt::BlockingQueuedConnection,
                              Q_RETURN_ARG(bool, writerOk),
                              Q_ARG(QString, dirPath_), Q_ARG(bool, options_.savePoints),
                              Q_ARG(bool, options_.saveVideo), Q_ARG(bool, options_.saveRadar),
                              Q_ARG(bool, options_.videoFromCameraFrames));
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
    durationSec_ = durationSec;
    // startedAt_ 取写线程就绪之后的时刻：上面建目录/开文件是阻塞调用（慢盘上
    // 可达几十毫秒），用它当起点会把这段算进"采集时长"，到点收尾就会早关一点。
    startedAt_ = QDateTime::currentDateTime();
    expireAt_ = startedAt_.addSecs(durationSec);
    windowStartMs_ = startedAt_.toMSecsSinceEpoch();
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
    // 就已经进了串口，不会被写进 raw_serial.dat。真机上实测（22:09:26 那次）：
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
    meta[QStringLiteral("rawSerialFile")] = QStringLiteral("raw_serial.dat");
    // 窗口起点之前收齐的帧（点击瞬间还在串口管线里的那一帧）不计入 frames.csv，
    // 否则首行就是"采集窗口之外"的数据，且必然配不到视频
    if (droppedBeforeWindow_ > 0) {
        meta[QStringLiteral("droppedBeforeWindow")] = droppedBeforeWindow_;
    }
    // 录制起点落在某帧传输中途 → 那一帧的字节不全在 raw_serial.dat 里，已丢弃。
    // 正常情况下每次采集都是 1（录制起点不可能正好落在帧边界上）。
    if (droppedStraddle_ > 0) {
        meta[QStringLiteral("droppedStraddleFrame")] = droppedStraddle_;
    }
    QStringList notes = metaNotes_;
    notes.append(QStringLiteral("frames.csv: camOffsetMs=视频帧时间-雷达帧时间(ms)，"
                                "camFrameIdx=该帧在 camera.avi 中的帧序号（空=无视频）"));
    notes.append(QStringLiteral("frames.csv: 对齐偏差上界=半个相机帧周期（30fps≈17ms），"
                                "超出则判为无匹配（该行视频列为空）"));
    if (options_.saveRadar) {
        notes.append(QStringLiteral("raw_serial.dat 只含完整帧：帧首/帧尾落在录制窗口之外的残帧"
                                    "已在落盘前剔除，剔除量见 rawTrimmedBytes / rawTrimmedFrames；"
                                    "文件从帧边界开始、到帧边界结束"));
        notes.append(QStringLiteral("写线程按帧配对：raw 里没有对应完整帧的结果不写 csv（丢弃数见"
                                    " droppedBundlesWithoutRawFrame），收尾时截掉没有 csv 行的整帧，"
                                    "保证 rawSerialFrames == frames.csv 行数"));
        notes.append(QStringLiteral("frames.csv 与 raw_serial.dat 逐帧对应：录制起点所在的那一帧"
                                    "（串口字节不全在窗口内，凑不齐 3072 chirp）不计入，"
                                    "丢弃数见 droppedStraddleFrame；rawSerialFrames 应等于 csv 行数"));
    }
    if (options_.saveDepth) {
        notes.append(QStringLiteral("depth_u16.raw 为 RealSense 原始深度序列："
                                    "uint16 小端、行主序、逐帧连续追加，米 = 像素值 × depthScale；"
                                    "depth_frames.csv 的 frameIdx 等于 camera.avi 帧序号，"
                                    "byteOffset 是该帧在 raw 中的起始字节"));
        notes.append(QStringLiteral("RGB 与深度取自同一次 pipeline frameset，"
                                    "但两路 sensor 曝光独立，depthOffsetMs 记的是两者时间戳差"));
    }
    if (savePoints_) {
        notes.append(QStringLiteral("points.jsonl 一行对应一帧点云；"
                                    "camera.avi 为摄像头原始分辨率的 MJPEG 视频"));
    } else {
        QStringList kept;
        if (options_.saveVideo) {
            kept.append(QStringLiteral("camera.avi"));
        }
        if (options_.saveRadar) {
            kept.append(QStringLiteral("raw_serial.dat"));
        }
        if (options_.saveDepth) {
            kept.append(QStringLiteral("depth_u16.raw + depth_frames.csv"));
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
