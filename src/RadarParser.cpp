#include "RadarParser.h"

#include <QDebug>
#include <QDateTime>
#include <QtEndian>
#include <algorithm>
#include <cmath>
#include <cstring>

namespace
{
const QByteArray kBagHead("ICLH");
const char kBagTail[] = "ICLT";
constexpr int kHeadLen = 8;
constexpr int kTailLen = 4;
constexpr int kChirpHeadLen = 4;
constexpr int kChirpTailLen = 4;
constexpr int kMaxBufferSize = 1024 * 1024;

// A frame is dopplerBins x kVirtualRx chirps. The frame length is a FIXED
// hardware property (kChirpsPerFrame = 128 x 24 = 3072 chirps), so this is a
// strict drift guard: a stuck frameNum counter cannot make the current-frame
// buffer grow beyond one exact frame.
constexpr int kMaxChirpsPerFrame = RadarProtocol::kChirpsPerFrame;
}

QVector<RadarFrame> RadarParser::consume(const QByteArray &raw, const QVector<ArrivalMark> &marks)
{
    if (!speedTimer_.isValid()) {
        speedTimer_.start();
    }

    stats_.bytesIn += raw.size();
    // 本批 raw 首字节在整条数据流里的绝对偏移：marks 里的偏移是相对本批的，
    // 解析器要用绝对偏移查表，所以在这里换算一次。
    const qint64 batchBase = streamOffset_;
    pending_.append(raw);
    streamOffset_ += raw.size();

    // 记下这批字节的到达时刻。没有标记（回放/测试）时按「现在」补一条，
    // 这样帧时间戳至少仍是单调的，且不会退化成一个巨大的负数。
    if (marks.isEmpty()) {
        arrivalMarks_.append(ArrivalMark{batchBase + raw.size(),
                                         QDateTime::currentMSecsSinceEpoch()});
    } else {
        for (const ArrivalMark &m : marks) {
            const qint64 end = qBound<qint64>(0, m.endOffset, raw.size());
            arrivalMarks_.append(ArrivalMark{batchBase + end, m.arrivedMs});
        }
    }

    QVector<RadarFrame> outFrames;

    const char *base = pending_.constData();
    const int total = pending_.size();
    int pos = 0;

    while (true) {
        if (total - pos < kHeadLen) {
            break;
        }

        // 从游标位置找包头。原来每解出一个包就 pending_.remove(0, n) 一次，
        // 一帧 1500+ 个包就是 1500+ 次把剩余缓冲整体前移；改成游标后整轮只在
        // 末尾统一丢弃已消费前缀一次。
        const int headIdx = pending_.indexOf(kBagHead, pos);
        if (headIdx < 0) {
            // No ICLH anywhere in the buffer. Keep ONLY the last kHeadLen-1
            // bytes (the longest possible split magic). The old code kept
            // kMaxBufferSize/10 = 100 KiB and silently threw away 90% of the
            // stream on every resync, which can drop valid data permanently.
            if (total - pos >= kMaxBufferSize) {
                const int keep = kHeadLen - 1;
                const int drop = total - pos - keep;
                pos = total - keep;
                stats_.resyncBytes += drop;
                // Rare, lossy event: report it unconditionally rather than let
                // the 1-per-second throttle swallow it.
                note(QStringLiteral("[Parser] 丢弃 %1 字节无 ICLH 的数据(仅保留可能的半包头)").arg(drop), true);
            }
            break;
        }

        if (headIdx > pos) {
            stats_.resyncBytes += (headIdx - pos);
            // The first resync (command ACKs before the first data bag) is an
            // expected, important event: report it unconditionally.
            note(QStringLiteral("[Parser] 跳过 %1 字节非 ICLH 数据后重新同步").arg(headIdx - pos),
                 stats_.bagsOk == 0);
            pos = headIdx;
        }

        const quint16 payloadLen = qFromLittleEndian<quint16>(reinterpret_cast<const uchar *>(base + pos + 4));
        const int totalLen = kHeadLen + static_cast<int>(payloadLen) + kTailLen;
        if (total - pos < totalLen) {
            break;
        }

        const int tailStart = pos + kHeadLen + static_cast<int>(payloadLen);
        if (std::memcmp(base + tailStart, kBagTail, kTailLen) != 0) {
            ++stats_.badTails;
            ++pos;
            ++stats_.resyncBytes;
            note(QStringLiteral("[Parser] ICLT 包尾校验失败(payloadLen=%1)，回退 1 字节重同步").arg(payloadLen));
            continue;
        }

        // 直接把指针传进去解析，不再为每个包 mid() 出一份 payload 副本
        const char *payload = base + pos + kHeadLen;
        const int payloadSize = static_cast<int>(payloadLen);
        ChirpView c1;
        ChirpView c2;
        if (decodeChirp(payload, payloadSize, 0, &c1)
            && decodeChirp(payload, payloadSize, c1.nextOffset, &c2)) {
            ++stats_.bagsOk;
            if (stats_.bagsOk == 1) {
                note(QStringLiteral("[Parser] 收到首个有效 ICLH 包(payload=%1 字节, 每chirp采样=%2)")
                         .arg(payloadLen)
                         .arg(c1.sampleNum), true);
            }

            // frameNum is a 4-bit counter that the radar increments once
            // per complete frame. Everything accumulated since the last
            // change is therefore one frame group. finishFrame() emits it
            // when it holds exactly the fixed 3072 chirps.
            const int frameNum = c1.frameNum;
            if (currentFrameNum_ == -1) {
                currentFrameNum_ = frameNum;
            } else if (frameNum != currentFrameNum_) {
                // 上一帧到此为止：本包首字节（pos）前一个字节就是它的最后一个
                // 字节，用这个位置查「当时哪批数据刚到主机」，作为该帧时间戳。
                const qint64 frameEndGlobal = pendingStartGlobal() + pos - 1;
                if (finishFrame(&outFrames, pos > 0 ? frameEndGlobal : -1)) {
                    updateSpeed();
                }
                resetFrameAccumulator();
                currentFrameNum_ = frameNum;
            }

            appendChirp(c1);
            appendChirp(c2);

            // Drift guard: never let a stuck frameNum grow the current-frame
            // buffer beyond one exact fixed frame.
            if (frameChirpCount_ > kMaxChirpsPerFrame) {
                const int removeChirps = frameChirpCount_ - kMaxChirpsPerFrame;
                if (frameSampleCount_ > 0) {
                    frameSamples_.remove(0, removeChirps * frameSampleCount_);
                }
                frameChirpCount_ = kMaxChirpsPerFrame;
                note(QStringLiteral("[Parser] chirp 溢出，丢弃 %1 个最旧 chirp").arg(removeChirps));
            }
        } else {
            ++stats_.badPayloads;
            note(QStringLiteral("[Parser] 包头/包尾正确但 chirp 负载无法解码(len=%1)").arg(payloadLen));
        }

        pos += totalLen;
    }

    // 整轮解析结束后才丢弃已消费的前缀：未解析完的半包原样留着等下一批字节
    if (pos > 0) {
        const qint64 consumedGlobal = pendingStartGlobal() + pos;
        if (pos >= pending_.size()) {
            pending_.clear();
        } else {
            pending_.remove(0, pos);
        }
        pruneArrivalMarks(consumedGlobal);
    }

    // Now that parsing is done, a healthy stream has bagsOk > 0. If bytes keep
    // arriving but NOT A SINGLE ICLH bag has ever been seen, the problem is
    // upstream of the DSP: baud rate, not-yet-in-data-mode, or a different
    // framing. Emit this AFTER the parse loop so a full chunk of valid data is
    // never misreported (the old pre-loop check warned on the first chunk).
    if (stats_.bagsOk == 0 && stats_.bytesIn > 4096) {
        note(QStringLiteral("[Parser] 已收到 %1 字节但仍未发现 ICLH 包头 — 请检查波特率、是否已进入数据模式、帧格式")
                 .arg(stats_.bytesIn));
    }

    // 有包但长期出不了完整帧，说明链路丢包导致每帧 chirp 数凑不齐 3072。
    if (stats_.framesDropped > 60 && stats_.framesOut == 0 && !warnedNoOutput_) {
        warnedNoOutput_ = true;
        note(QStringLiteral("[Parser] 已丢弃 %1 个不完整帧仍无输出: 完整帧固定为 %2 个 chirp，"
                            "请检查串口链路是否丢包、波特率是否匹配")
                 .arg(stats_.framesDropped)
                 .arg(RadarProtocol::kChirpsPerFrame), true);
    }

    return outFrames;
}

qint64 RadarParser::arrivalMsForGlobal(qint64 globalPos) const
{
    if (arrivalMarks_.isEmpty()) {
        return 0;
    }
    // 第一个 endOffset > globalPos 的标记，就是包含该字节的那一批
    const auto it = std::lower_bound(arrivalMarks_.cbegin(), arrivalMarks_.cend(), globalPos,
                                     [](const ArrivalMark &m, qint64 v) {
                                         return m.endOffset <= v;
                                     });
    if (it == arrivalMarks_.cend()) {
        return arrivalMarks_.last().arrivedMs;
    }
    return it->arrivedMs;
}

void RadarParser::pruneArrivalMarks(qint64 consumedGlobal)
{
    // 保留最后一条「已消费」的标记：半包可能跨批，后续查的偏移仍可能落在
    // 它里面，留一条能给出正确上界，而不是把表清空后回退到当前时刻。
    while (arrivalMarks_.size() > 1 && arrivalMarks_.at(1).endOffset <= consumedGlobal) {
        arrivalMarks_.removeFirst();
    }
}

bool RadarParser::finishFrame(QVector<RadarFrame> *outFrames, qint64 frameEndGlobalPos)
{
    const int chirps = frameChirpCount_;
    stats_.lastChirpCount = chirps;
    stats_.lastSampleCount = frameSampleCount_;

    // 帧长是固定硬件参数：128 个多普勒循环 x 24 虚拟天线 = 3072 chirps。
    // 不再从数据学习：凑不齐 3072 的组（刚接入流中途的半帧、丢包、
    // frameNum 跳变）直接丢弃，凑齐即立刻输出，无需等待确认帧。
    const bool complete = (chirps == RadarProtocol::kChirpsPerFrame)
                       && (frameSampleCount_ > 0);

    if (!complete) {
        ++stats_.framesDropped;
        note(QStringLiteral("[Parser] 帧被丢弃: 收到 %1 chirps (固定帧长 %2, 每chirp采样=%3) — "
                            "可能刚接入数据流中途或链路丢包")
                 .arg(chirps)
                 .arg(RadarProtocol::kChirpsPerFrame)
                 .arg(frameSampleCount_));
        return false;
    }

    // The DSP uses a single sample stride for the whole frame, so a frame with
    // mixed chirp widths is corrupt.
    if (frameSampleMismatch_) {
        ++stats_.framesDropped;
        note(QStringLiteral("[Parser] 帧被丢弃: 同一帧内 chirp 采样数不一致 (%1 / %2)")
                 .arg(frameMismatchSamples_)
                 .arg(frameSampleCount_));
        return false;
    }

    RadarFrame frame;
    // 时间戳 = 该帧最后一个字节被主机接收的时刻。原来用 currentDateTime()，
    // 那是「解析完这一帧」的时刻：串口聚合窗口、跨线程排队、解析耗时全被算进
    // 时间戳里，既偏晚又随负载抖动，和摄像头帧的时间戳不在同一基准上。
    const qint64 arrivedMs = (frameEndGlobalPos >= 0) ? arrivalMsForGlobal(frameEndGlobalPos) : 0;
    frame.timestamp = (arrivedMs > 0) ? QDateTime::fromMSecsSinceEpoch(arrivedMs)
                                      : QDateTime::currentDateTime();
    frame.chirpCount = chirps;
    frame.sampleCount = frameSampleCount_;
    // 整块搬运：原来要逐 chirp 追加 3072 次，每帧白拷 3 MB
    frame.realSamples = std::move(frameSamples_);
    outFrames->push_back(std::move(frame));
    ++stats_.framesOut;
    ++totalFrames_;
    if (stats_.framesOut == 1) {
        note(QStringLiteral("[Parser] 首个完整帧输出: %1 chirps × %2 采样")
                 .arg(chirps)
                 .arg(frameSampleCount_), true);
    }
    return true;
}

void RadarParser::resetFrameAccumulator()
{
    // std::move 之后 frameSamples_ 已空；这里只需重置计数与容量提示
    frameSamples_.clear();
    frameChirpCount_ = 0;
    frameSampleCount_ = 0;
    frameSampleMismatch_ = false;
    frameMismatchSamples_ = 0;
}

double RadarParser::parseSpeedFps() const
{
    return speedFps_;
}

void RadarParser::reset()
{
    const int dropped = pending_.size();
    pending_.clear();
    // 重新开始推流后旧字节的到达时刻没有意义了，一并清掉
    arrivalMarks_.clear();
    streamOffset_ = 0;
    resetFrameAccumulator();
    currentFrameNum_ = -1;
    diagnostics_.clear();
    if (dropped > 0) {
        note(QStringLiteral("[Parser] 已复位: 清除 %1 字节缓冲及半帧(来自配置阶段)").arg(dropped), true);
    } else {
        note(QStringLiteral("[Parser] 已复位，等待数据模式首帧 (固定帧长 %1 chirps)")
                 .arg(RadarProtocol::kChirpsPerFrame), true);
    }
}

QString RadarParser::statsText() const
{
    return QStringLiteral("包 %1 / 尾错 %2 / 负载错 %3 / 帧出 %4 / 帧弃 %5 (chirp %6 / 固定帧长 %7)")
        .arg(stats_.bagsOk)
        .arg(stats_.badTails)
        .arg(stats_.badPayloads)
        .arg(stats_.framesOut)
        .arg(stats_.framesDropped)
        .arg(stats_.lastChirpCount)
        .arg(RadarProtocol::kChirpsPerFrame);
}

QString RadarParser::takeDiagnostics()
{
    QString out;
    out.swap(diagnostics_);
    return out;
}

void RadarParser::note(const QString &line, bool always)
{
    if (!always && diagTimer_.isValid() && diagTimer_.elapsed() < 1000) {
        return;
    }
    if (!always) {
        diagTimer_.start();
    }
    if (diagnostics_.size() > 8192) {
        diagnostics_.clear();
    }
    diagnostics_.append(line);
    diagnostics_.append(QLatin1Char('\n'));
}

bool RadarParser::decodeChirp(const char *payload, int payloadSize, int offset, ChirpView *out) const
{
    if (offset + kChirpHeadLen > payloadSize) {
        return false;
    }

    const uchar *head = reinterpret_cast<const uchar *>(payload + offset);
    const int sampleNum = ((((head[2] & 0x0F) << 8) | head[3]) + 1) * 2;
    const int dataLen = sampleNum * 2;
    const int tailOffset = offset + kChirpHeadLen + dataLen;
    if (tailOffset + kChirpTailLen > payloadSize) {
        return false;
    }

    const uchar *tail = reinterpret_cast<const uchar *>(payload + tailOffset);
    out->samples = payload + offset + kChirpHeadLen;
    out->sampleNum = sampleNum;
    out->frameNum = ((tail[2] >> 4) & 0x0F) + 1;
    out->nextOffset = tailOffset + kChirpTailLen;
    return true;
}

void RadarParser::appendChirp(const ChirpView &chirp)
{
    if (frameSampleCount_ == 0) {
        frameSampleCount_ = chirp.sampleNum;
    } else if (chirp.sampleNum != frameSampleCount_) {
        // 一帧内采样数必须一致，否则 DSP 的步长失效；先记下来，
        // 整帧丢弃，与原来在 finishFrame 里逐 chirp 检查的效果相同。
        frameSampleMismatch_ = true;
        frameMismatchSamples_ = chirp.sampleNum;
    }

    const int base = frameSamples_.size();
    frameSamples_.resize(base + chirp.sampleNum);
    double *dst = frameSamples_.data() + base;
    const uchar *src = reinterpret_cast<const uchar *>(chirp.samples);
    for (int i = 0; i < chirp.sampleNum; ++i) {
        const quint16 raw = quint16((quint16(src[2 * i]) << 8) | quint16(src[2 * i + 1]));
        dst[i] = static_cast<double>(static_cast<qint16>(raw));
    }
    ++frameChirpCount_;
}

void RadarParser::updateSpeed()
{
    const qint64 elapsedMs = speedTimer_.elapsed();
    if (elapsedMs < 1000) {
        return;
    }

    const qint64 framesDiff = totalFrames_ - lastFrames_;
    speedFps_ = static_cast<double>(framesDiff) * 1000.0 / static_cast<double>(elapsedMs);
    lastFrames_ = totalFrames_;
    speedTimer_.restart();
}
