#include "RadarParser.h"

#include <QDebug>
#include <QtEndian>
#include <cmath>

namespace
{
const QByteArray kBagHead("ICLH");
const QByteArray kBagTail("ICLT");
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

QVector<RadarFrame> RadarParser::consume(const QByteArray &raw)
{
    if (!speedTimer_.isValid()) {
        speedTimer_.start();
    }

    stats_.bytesIn += raw.size();
    pending_.append(raw);
    QVector<RadarFrame> outFrames;

    while (true) {
        if (pending_.size() < kHeadLen) {
            break;
        }

        const int headIdx = pending_.indexOf(kBagHead);
        if (headIdx < 0) {
            // No ICLH anywhere in the buffer. Keep ONLY the last kHeadLen-1
            // bytes (the longest possible split magic). The old code kept
            // kMaxBufferSize/10 = 100 KiB and silently threw away 90% of the
            // stream on every resync, which can drop valid data permanently.
            if (pending_.size() >= kMaxBufferSize) {
                const int keep = kHeadLen - 1;
                const int drop = pending_.size() - keep;
                pending_ = pending_.right(keep);
                stats_.resyncBytes += drop;
                // Rare, lossy event: report it unconditionally rather than let
                // the 1-per-second throttle swallow it.
                note(QStringLiteral("[Parser] 丢弃 %1 字节无 ICLH 的数据(仅保留可能的半包头)").arg(drop), true);
            }
            break;
        }

        if (headIdx > 0) {
            pending_.remove(0, headIdx);
            stats_.resyncBytes += headIdx;
            // The first resync (command ACKs before the first data bag) is an
            // expected, important event: report it unconditionally.
            note(QStringLiteral("[Parser] 跳过 %1 字节非 ICLH 数据后重新同步").arg(headIdx),
                 stats_.bagsOk == 0);
            continue;
        }

        const quint16 payloadLen = qFromLittleEndian<quint16>(reinterpret_cast<const uchar *>(pending_.constData() + 4));
        const int totalLen = kHeadLen + static_cast<int>(payloadLen) + kTailLen;
        if (pending_.size() < totalLen) {
            break;
        }

        const int tailStart = kHeadLen + static_cast<int>(payloadLen);
        const QByteArray tail = pending_.mid(tailStart, kTailLen);
        if (tail != kBagTail) {
            ++stats_.badTails;
            pending_.remove(0, 1);
            ++stats_.resyncBytes;
            note(QStringLiteral("[Parser] ICLT 包尾校验失败(payloadLen=%1)，回退 1 字节重同步").arg(payloadLen));
            continue;
        }

        const QByteArray payload = pending_.mid(kHeadLen, payloadLen);
        ChirpData c1;
        ChirpData c2;
        if (parseOuterPacket(payload, c1, c2)) {
            ++stats_.bagsOk;
            if (stats_.bagsOk == 1) {
                note(QStringLiteral("[Parser] 收到首个有效 ICLH 包(payload=%1 字节, 每chirp采样=%2)")
                         .arg(payloadLen)
                         .arg(c1.samples.size()), true);
            }

            const int frameNum = c1.frameNum;
            if (currentFrameNum_ == -1) {
                currentFrameNum_ = frameNum;
            } else if (frameNum != currentFrameNum_) {
                // frameNum is a 4-bit counter that the radar increments once
                // per complete frame. Everything accumulated since the last
                // change is therefore one frame group. finishFrame() emits it
                // when it holds exactly the fixed 3072 chirps.
                if (finishFrame(currentFrameChirps_, &outFrames)) {
                    updateSpeed();
                }
                currentFrameChirps_.clear();
                currentFrameNum_ = frameNum;
            }

            currentFrameChirps_.push_back(std::move(c1));
            currentFrameChirps_.push_back(std::move(c2));

            // Drift guard: never let a stuck frameNum grow the current-frame
            // buffer beyond one exact fixed frame.
            if (currentFrameChirps_.size() > kMaxChirpsPerFrame) {
                const int removeCount = currentFrameChirps_.size() - kMaxChirpsPerFrame;
                currentFrameChirps_.remove(0, removeCount);
                note(QStringLiteral("[Parser] chirp 溢出，丢弃 %1 个最旧 chirp").arg(removeCount));
            }
        } else {
            ++stats_.badPayloads;
            note(QStringLiteral("[Parser] 包头/包尾正确但 chirp 负载无法解码(len=%1)").arg(payloadLen));
        }

        pending_.remove(0, totalLen);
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

bool RadarParser::finishFrame(const QVector<ChirpData> &group,
                              QVector<RadarFrame> *outFrames)
{
    const int chirps = group.size();
    stats_.lastChirpCount = chirps;
    stats_.lastSampleCount = group.isEmpty() ? 0 : group.first().samples.size();

    // 帧长是固定硬件参数：128 个多普勒循环 x 24 虚拟天线 = 3072 chirps。
    // 不再从数据学习：凑不齐 3072 的组（刚接入流中途的半帧、丢包、
    // frameNum 跳变）直接丢弃，凑齐即立刻输出，无需等待确认帧。
    const bool complete = (chirps == RadarProtocol::kChirpsPerFrame)
                       && (stats_.lastSampleCount > 0);

    if (!complete) {
        ++stats_.framesDropped;
        note(QStringLiteral("[Parser] 帧被丢弃: 收到 %1 chirps (固定帧长 %2, 每chirp采样=%3) — "
                            "可能刚接入数据流中途或链路丢包")
                 .arg(chirps)
                 .arg(RadarProtocol::kChirpsPerFrame)
                 .arg(stats_.lastSampleCount));
        return false;
    }

    // The DSP uses a single sample stride for the whole frame, so a frame with
    // mixed chirp widths is corrupt.
    for (const ChirpData &chirp : group) {
        if (chirp.samples.size() != stats_.lastSampleCount) {
            ++stats_.framesDropped;
            note(QStringLiteral("[Parser] 帧被丢弃: 同一帧内 chirp 采样数不一致 (%1 / %2)")
                     .arg(chirp.samples.size())
                     .arg(stats_.lastSampleCount));
            return false;
        }
    }

    RadarFrame frame;
    frame.timestamp = QDateTime::currentDateTime();
    frame.chirpCount = chirps;
    frame.sampleCount = stats_.lastSampleCount;
    frame.realSamples.reserve(chirps * frame.sampleCount);
    for (const ChirpData &chirp : group) {
        frame.realSamples += chirp.samples;
    }
    outFrames->push_back(std::move(frame));
    ++stats_.framesOut;
    ++totalFrames_;
    if (stats_.framesOut == 1) {
        note(QStringLiteral("[Parser] 首个完整帧输出: %1 chirps × %2 采样")
                 .arg(chirps)
                 .arg(frame.sampleCount), true);
    }
    return true;
}

double RadarParser::parseSpeedFps() const
{
    return speedFps_;
}

void RadarParser::reset()
{
    const int dropped = pending_.size();
    pending_.clear();
    currentFrameChirps_.clear();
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

bool RadarParser::parseOuterPacket(const QByteArray &payload, ChirpData &c1, ChirpData &c2)
{
    int nextOffset = 0;
    if (!parseOneChirp(payload, 0, c1, nextOffset)) {
        return false;
    }
    if (!parseOneChirp(payload, nextOffset, c2, nextOffset)) {
        return false;
    }
    return true;
}

bool RadarParser::parseOneChirp(const QByteArray &payload, int offset, ChirpData &chirp, int &nextOffset)
{
    if (offset + kChirpHeadLen > payload.size()) {
        return false;
    }

    const uchar *head = reinterpret_cast<const uchar *>(payload.constData() + offset);
    const int sampleNum = ((((head[2] & 0x0F) << 8) | head[3]) + 1) * 2;
    const int dataLen = sampleNum * 2;
    const int tailOffset = offset + kChirpHeadLen + dataLen;
    if (tailOffset + kChirpTailLen > payload.size()) {
        return false;
    }

    chirp.samples.clear();
    chirp.samples.reserve(sampleNum);
    const char *sampleData = payload.constData() + offset + kChirpHeadLen;
    for (int i = 0; i < sampleNum; ++i) {
        const qint16 v = qFromBigEndian<qint16>(reinterpret_cast<const uchar *>(sampleData + i * 2));
        chirp.samples.push_back(static_cast<double>(v));
    }

    const uchar *tail = reinterpret_cast<const uchar *>(payload.constData() + tailOffset);
    chirp.frameNum = ((tail[2] >> 4) & 0x0F) + 1;
    nextOffset = tailOffset + kChirpTailLen;
    return true;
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
