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
                            bool videoFromCameraFrames, qint64 t0Ms, SessionSyncCollector *sync)
{
    dirPath_ = dirPath;
    savePoints_ = savePoints;
    saveVideo_ = saveVideo;
    videoFromCameraFrames_ = videoFromCameraFrames;
    t0Ms_ = t0Ms;
    sync_ = sync;
    framesSaved_ = 0;
    rawFlushMb_ = 0;
    skippedBundles_ = 0;
    firstFrameAnnounced_ = false;
    videoIdxByCamTs_.clear();
    video_.close(); // 上一次采集残留（正常为已关闭状态）
    rawFile_.close();
    videoCsv_.close();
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

    // 串口原始字节：整个采集窗口内先按帧切好，只把完整帧写进 huawei.dat。
    // 录制起止几乎必然落在某帧传输中途，那一帧的头/尾字节在窗口外，写进文件
    // 既是一个不可用的残帧，又会让「时间戳表第 i 行 ↔ dat 第 i 帧」整体错位。
    // 由本线程持盘，主线程只负责转发，不碰磁盘。
    if (saveRadar) {
        rawFile_.setFileName(dir.filePath(QStringLiteral("huawei.dat")));
        if (!rawFile_.open(QIODevice::WriteOnly)) {
            emit ioError(QStringLiteral("无法创建 huawei.dat: %1").arg(rawFile_.errorString()));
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

    // 华为雷达的帧索引：帧号 = huawei.dat 里的帧序。byteOffset/bytes 由切片器
    // 的帧边界给出，所以「按第 i 行去 dat 里取数据」不需要再算任何偏移。
    // 不保存雷达数据时整份文件都不建 —— 留着空表只会让下游以为这一路掉了。
    if (saveRadar) {
        huaweiCsv_.setFileName(dir.filePath(QStringLiteral("huawei_timestamps.csv")));
        if (!huaweiCsv_.open(QIODevice::WriteOnly | QIODevice::Text)) {
            emit ioError(QStringLiteral("无法创建 huawei_timestamps.csv: %1")
                             .arg(huaweiCsv_.errorString()));
            return false;
        }
        huaweiCsv_.write(
            "frameIdx,tsMs,offsetMs,byteOffset,bytes,chirpCount,sampleCount,pointCount\n");
    } else {
        huaweiCsv_.setFileName(QString());
    }

    // 视频自己的时间戳：帧号 = video.avi 里的帧序，与雷达帧无关（相机帧流模式
    // 下视频 30 fps、雷达 10 fps，两者不是一一对应）。
    // 不保存视频时就不建这个文件 —— 留一个空表容易被误读成"视频这一路丢了"。
    if (saveVideo_) {
        videoCsv_.setFileName(dir.filePath(QStringLiteral("video_timestamps.csv")));
        if (!videoCsv_.open(QIODevice::WriteOnly | QIODevice::Text)) {
            emit ioError(QStringLiteral("无法创建 video_timestamps.csv: %1")
                             .arg(videoCsv_.errorString()));
            return false;
        }
        videoCsv_.write("frameIdx,tsMs,offsetMs\n");
    } else {
        videoCsv_.setFileName(QString());
    }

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
        emit ioError(QStringLiteral("huawei.dat 写入失败，后续帧仍会尝试写入"));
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
        && !video_.open(dir.filePath(QStringLiteral("video.avi")), size.width(), size.height())) {
        emit ioError(QStringLiteral("无法创建 video.avi"));
        return;
    }
    if (!video_.isOpen()) {
        return;
    }
    const int idx = video_.addFrame(jpeg, tsMs);
    if (idx >= 0) {
        // 视频有自己的时间戳表：帧号 = video.avi 的帧序，时刻 = 这帧被相机采到的时刻
        videoCsv_.write(QStringLiteral("%1,%2,%3\n")
                            .arg(idx)
                            .arg(tsMs)
                            .arg(tsMs - t0Ms_)
                            .toUtf8());
        if (sync_) {
            sync_->note(SessionSyncCollector::Video, idx, tsMs);
        }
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

    // 深度有自己的帧号：depth.raw 第 i 帧就是 frameIdx=i。以前直接借用视频帧号，
    // 一旦某一帧 JPEG 写失败，深度就会跟着缺号，两边都说不清少的是哪一帧。
    // 现在靠 rgbFrameIdx 列做对应，缺视频帧时留空但不影响深度序列本身。
    const int frameIdx = depthFrames_;
    int rgbFrameIdx = -1;
    if (saveVideo_ && videoFromCameraFrames_) {
        rgbFrameIdx = video_.frameCount() - 1;
    }

    if (!depthFile_.isOpen()) {
        const QDir dir(dirPath_);
        depthFile_.setFileName(dir.filePath(QStringLiteral("depth.raw")));
        depthCsv_.setFileName(dir.filePath(QStringLiteral("depth_timestamps.csv")));
        if (!depthFile_.open(QIODevice::WriteOnly)
            || !depthCsv_.open(QIODevice::WriteOnly | QIODevice::Text)) {
            emit ioError(QStringLiteral("无法创建深度序列文件: %1 / %2")
                             .arg(depthFile_.errorString(), depthCsv_.errorString()));
            depthFile_.close();
            depthCsv_.close();
            return;
        }
        depthCsv_.write("frameIdx,tsMs,offsetMs,byteOffset,bytes,width,height,"
                        "depthScale,rgbFrameIdx,rgbDeltaMs\n");
    }

    const qint64 byteOffset = depthBytes_;
    if (depthFile_.write(z16) != z16.size()) {
        emit ioError(QStringLiteral("depth.raw 写入失败"));
        return;
    }
    const qint64 offsetMs = depthTsMs - rgbTsMs;
    maxDepthOffsetMs_ = qMax(maxDepthOffsetMs_, qAbs(offsetMs));
    depthBytes_ += z16.size();
    ++depthFrames_;
    depthWidth_ = width;
    depthHeight_ = height;
    depthScale_ = depthScale;
    if (sync_) {
        sync_->note(SessionSyncCollector::Depth, frameIdx, depthTsMs);
    }

    const QByteArray line = QStringLiteral("%1,%2,%3,%4,%5,%6,%7,%8,%9,%10\n")
                                .arg(frameIdx)
                                .arg(depthTsMs)
                                .arg(depthTsMs - t0Ms_)
                                .arg(byteOffset)
                                .arg(z16.size())
                                .arg(width)
                                .arg(height)
                                .arg(depthScale, 0, 'g', 6)
                                .arg(rgbFrameIdx >= 0 ? QString::number(rgbFrameIdx) : QString())
                                .arg(offsetMs)
                                .toUtf8();
    depthCsv_.write(line);
    // 深度 640x480@30 ≈ 18 MB/s，每 4 MB flush 一次（约 7 帧）
    if ((byteOffset >> 22) != (depthBytes_ >> 22)) {
        depthFile_.flush();
    }
}

void RecordingWriter::saveBundle(const RecordBundle &b)
{
    // 既不存雷达原始数据、也不按雷达帧抽视频帧时，这个回调没有任何东西可写
    const bool writeVideoHere = saveVideo_ && !videoFromCameraFrames_;
    if (!huaweiCsv_.isOpen() && !writeVideoHere) {
        return;
    }
    // dat 里没有对应完整帧的雷达帧一律不记（也不写点云/视频）。
    // 串口字节是同步转发、解析结果要跨两个工作线程才回来，起始那一帧可能
    // 已经在解析管线里收齐、但它的字节只有一半落在录制窗口内。写一行没有
    // 数据支撑的时间戳表会让后面所有帧按行号取数时错开一格。
    if (!rawFile_.fileName().isEmpty()
        && rawSlicer_.writtenFrames() <= framesSaved_) {
        ++skippedBundles_;
        return;
    }

    QDir dir(dirPath_);

    // 视频帧 -> video.avi（首帧打开文件并定分辨率）
    int camFrameIdx = -1;
    if (saveVideo_ && videoFromCameraFrames_) {
        // 相机帧流模式：视频已经在 saveCameraFrame 里按 30fps 写满了，
        // 这里只负责把这一行指向那个视频帧序号（全量配对在 sync.csv 里）。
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
        camFrameIdx = idx;
    } else if (saveVideo_ && b.hasCam && !b.camJpeg.isEmpty()) {
        if (!video_.isOpen()
            && !video_.open(dir.filePath(QStringLiteral("video.avi")),
                            b.camWidth, b.camHeight)) {
            emit ioError(QStringLiteral("无法创建 video.avi"));
        }
        if (video_.isOpen()) {
            const qint64 camTs = b.radarTsMs + b.camOffsetMs;
            const int idx = video_.addFrame(b.camJpeg, camTs);
            if (idx >= 0) {
                camFrameIdx = idx;
                videoCsv_.write(QStringLiteral("%1,%2,%3\n")
                                    .arg(idx)
                                    .arg(camTs)
                                    .arg(camTs - t0Ms_)
                                    .toUtf8());
                if (sync_) {
                    sync_->note(SessionSyncCollector::Video, idx, camTs);
                }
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

    // 华为雷达的时间戳表：帧号 = huawei.dat 的帧序，byteOffset 由整帧切片器
    // 给出（第 n 帧起点 = 第 n-1 帧终点）。没保存原始字节时这两列留空。
    QString byteOffset;
    QString bytes;
    if (!rawFile_.fileName().isEmpty() && framesSaved_ < rawSlicer_.writtenFrames()) {
        const qint64 begin = rawSlicer_.frameEnd(framesSaved_ - 1);
        const qint64 end = rawSlicer_.frameEnd(framesSaved_);
        byteOffset = QString::number(begin);
        bytes = QString::number(end - begin);
    }
    huaweiCsv_.write(QStringLiteral("%1,%2,%3,%4,%5,%6,%7,%8\n")
                         .arg(framesSaved_)
                         .arg(b.radarTsMs)
                         .arg(b.radarTsMs - t0Ms_)
                         .arg(byteOffset)
                         .arg(bytes)
                         .arg(b.chirpCount)
                         .arg(b.sampleCount)
                         .arg(b.pointCount)
                         .toUtf8());
    if (sync_) {
        sync_->note(SessionSyncCollector::Huawei, framesSaved_, b.radarTsMs);
    }
    ++framesSaved_;
    if (!firstFrameAnnounced_) {
        firstFrameAnnounced_ = true;
        emit firstFrameSaved(QDateTime::currentMSecsSinceEpoch(), b.radarTsMs,
                             camFrameIdx >= 0 || b.hasCam);
    }
}

void RecordingWriter::finish(const QJsonObject &meta)
{
    // 原始字节先落盘再关：finish 由主线程排队投递，排在本批 appendRaw 之后，
    // 顺序有保证。收尾时切片器把最后一组的尾巴丢掉（它不可能在时间戳表里有
    // 对应行），所以文件一定停在帧边界上。
    rawSlicer_.end();
    // 停止采集那一刻，串口字节已经到齐、解析结果却还在管线里排队：dat 里会
    // 多出一两个「完整但没有时间戳行」的帧。把它们整帧截掉（文件仍停在帧边界），
    // 保证时间戳表行数 == dat 完整帧数，宁可少存一帧也不制造错位。
    if (!rawFile_.fileName().isEmpty()
        && rawSlicer_.writtenFrames() > framesSaved_) {
        const qint64 keepBytes = rawSlicer_.keepFrames(framesSaved_);
        if (rawFile_.isOpen() && !rawFile_.resize(keepBytes)) {
            emit ioError(QStringLiteral("huawei.dat 收尾截断失败，"
                                        "文件可能比 huawei_timestamps.csv 多出整帧"));
        }
    }
    if (rawFile_.isOpen()) {
        rawFile_.flush();
        rawFile_.close();
    }
    if (huaweiCsv_.isOpen()) {
        huaweiCsv_.flush();
        huaweiCsv_.close();
    }
    if (videoCsv_.isOpen()) {
        videoCsv_.flush();
        videoCsv_.close();
    }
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

    // huawei.dat 只含完整帧。记录整帧切片的结果，方便解释
    // 「串口明明收到 N 字节，文件却小了一点」以及复核时间戳表 ↔ dat 一一对应。
    if (!rawFile_.fileName().isEmpty()) {
        root[QStringLiteral("huaweiFrames")] = rawSlicer_.writtenFrames();
        root[QStringLiteral("huaweiFileBytes")] = rawSlicer_.written();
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

    // 时间基准：四份 *_timestamps.csv 与 sync.csv 的 offsetMs 都是 tsMs - t0
    QJsonObject timeBase;
    timeBase[QStringLiteral("t0Ms")] = double(t0Ms_);
    timeBase[QStringLiteral("offsetColumn")] = QStringLiteral("offsetMs = tsMs - t0Ms");
    root[QStringLiteral("timeBase")] = timeBase;

    if (depthFrames_ > 0) {
        QJsonObject d;
        d[QStringLiteral("file")] = QStringLiteral("depth.raw");
        d[QStringLiteral("index")] = QStringLiteral("depth_timestamps.csv");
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
            "depth_timestamps.csv 的 frameIdx = depth.raw 的帧序；"
            "rgbFrameIdx 列给出同刻的视频帧号，rgbDeltaMs 是两路时间戳之差");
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
        v[QStringLiteral("file")] = QStringLiteral("video.avi");
        v[QStringLiteral("index")] = QStringLiteral("video_timestamps.csv");
        v[QStringLiteral("codec")] = QStringLiteral("MJPEG");
        v[QStringLiteral("frames")] = video_.frameCount();
        v[QStringLiteral("fps")] = video_.fps();
        v[QStringLiteral("width")] = video_.width();
        v[QStringLiteral("height")] = video_.height();
        v[QStringLiteral("frameMapping")] = QStringLiteral(
            "video_timestamps.csv 的 frameIdx = video.avi 的帧序；"
            "sync.csv 给出每个对齐单元对应的视频帧号与对齐误差");
        root[QStringLiteral("video")] = v;
    }

    if (framesSaved_ > 0) {
        QJsonObject h;
        h[QStringLiteral("file")] = QStringLiteral("huawei.dat");
        h[QStringLiteral("index")] = QStringLiteral("huawei_timestamps.csv");
        h[QStringLiteral("frames")] = framesSaved_;
        h[QStringLiteral("format")] = QStringLiteral(
            "整帧串口字节，帧边界对齐；第 i 帧 = 从 huawei_timestamps.csv 第 i 行的 "
            "byteOffset 起 bytes 个字节");
        root[QStringLiteral("huaweiRadar")] = h;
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
        // 两个都不存就只剩一个空的时间戳表，没有意义，直接拒绝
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

    // 录制窗口起点（四路共同时基 t0）必须在写线程开文件之前定下来：四份
    // *_timestamps.csv 与 sync.csv 的 offsetMs 都以它为基准，写线程一启动就可能
    // 开始写第一帧，事后再补 t0 会让开头几行的偏移算错。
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
    // 跨线程调用 start（写线程事件循环已启动，阻塞等待返回值）。
    // 用 functor 而不是按名字 invokeMethod：要顺带把 t0 与帧索引收集器传进去，
    // 后者是普通 C++ 指针，按字符串签名传参容易踩元类型的坑。
    bool writerOk = false;
    QMetaObject::invokeMethod(
        writer_,
        [this, &writerOk, t0Ms]() {
            writerOk = writer_->start(dirPath_, options_.savePoints, options_.saveVideo,
                                      options_.saveRadar, options_.videoFromCameraFrames,
                                      t0Ms, syncCollector_);
        },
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
    notes.append(QStringLiteral("四路各存一个数据文件 + 一份自己的时间戳表："
                                "video.avi/video_timestamps.csv、depth.raw/depth_timestamps.csv、"
                                "huawei.dat/huawei_timestamps.csv、ti.bin/ti_timestamps.csv"));
    notes.append(QStringLiteral("每份时间戳表的 frameIdx = 该数据文件里的帧序，"
                                "offsetMs = tsMs - session.json 的 t0Ms（四路同一基准）"));
    notes.append(QStringLiteral("sync.csv 是帧同步表：一行 = 一个对齐单元，给出四路各自的"
                                "原始帧号（*Idx）、相对 t0 的偏移（*OffsetMs）与对齐误差（*ErrMs，"
                                "正=该路比基准晚）；maxAbsErrMs 是最坏误差，flag=warn 表示"
                                "该路这一刻没有真正对齐的帧（掉帧/断流）"));
    if (options_.saveRadar) {
        notes.append(QStringLiteral("huawei.dat 只含完整帧：帧首/帧尾落在录制窗口之外的残帧"
                                    "已在落盘前剔除，剔除量见 rawTrimmedBytes / rawTrimmedFrames；"
                                    "文件从帧边界开始、到帧边界结束"));
        notes.append(QStringLiteral("写线程按帧配对：dat 里没有对应完整帧的结果不写时间戳表"
                                    "（丢弃数见 droppedBundlesWithoutRawFrame），收尾时截掉没有"
                                    "表行的整帧，保证 huaweiFrames == huawei_timestamps.csv 行数"));
        notes.append(QStringLiteral("录制起点所在的那一帧（串口字节不全在窗口内，凑不齐 3072 chirp）"
                                    "不计入，丢弃数见 droppedStraddleFrame"));
    }
    if (options_.saveDepth) {
        notes.append(QStringLiteral("depth.raw 为 RealSense 原始深度序列："
                                    "uint16 小端、行主序、逐帧连续追加，米 = 像素值 × depthScale；"
                                    "depth_timestamps.csv 的 frameIdx = depth.raw 的帧序，"
                                    "byteOffset 是该帧在 raw 中的起始字节，"
                                    "rgbFrameIdx 是同刻的视频帧号"));
        notes.append(QStringLiteral("RGB 与深度取自同一次 pipeline frameset，"
                                    "但两路 sensor 曝光独立，rgbDeltaMs 记的是两者时间戳差"));
    }
    if (savePoints_) {
        notes.append(QStringLiteral("points.jsonl 一行对应一帧点云；"
                                    "video.avi 为摄像头原始分辨率的 MJPEG 视频"));
    } else {
        QStringList kept;
        if (options_.saveVideo) {
            kept.append(QStringLiteral("video.avi + video_timestamps.csv"));
        }
        if (options_.saveRadar) {
            kept.append(QStringLiteral("huawei.dat + huawei_timestamps.csv"));
        }
        if (options_.saveDepth) {
            kept.append(QStringLiteral("depth.raw + depth_timestamps.csv"));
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
