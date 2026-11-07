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
constexpr int kTx = 3;
constexpr int kChirpNum = 128;
constexpr int kRx = 8;
constexpr int kAllChirpNum = kTx * kChirpNum;
constexpr int kExpectedChirpPerFrame = kAllChirpNum * kRx;
constexpr int kMaxBufferSize = 1024 * 1024;
}

QVector<RadarFrame> RadarParser::consume(const QByteArray &raw)
{
    if (!speedTimer_.isValid()) {
        speedTimer_.start();
    }

    pending_.append(raw);
    QVector<RadarFrame> outFrames;

    while (true) {
        if (pending_.size() < kHeadLen) {
            break;
        }

        const int headIdx = pending_.indexOf(kBagHead);
        if (headIdx < 0) {
            if (pending_.size() > kMaxBufferSize) {
                pending_ = pending_.right(kMaxBufferSize / 10);
            }
            break;
        }

        if (headIdx > 0) {
            pending_.remove(0, headIdx);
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
            pending_.remove(0, 1);
            continue;
        }

        const QByteArray payload = pending_.mid(kHeadLen, payloadLen);
        ChirpData c1;
        ChirpData c2;
        if (parseOuterPacket(payload, c1, c2)) {
            const int frameNum = c1.frameNum;
            if (currentFrameNum_ == -1) {
                currentFrameNum_ = frameNum;
                // qInfo().noquote() << QStringLiteral("[Parser] init frame=%1").arg(currentFrameNum_);
            } else if (frameNum != currentFrameNum_) {
                // qInfo().noquote() << QStringLiteral("[Parser] frame changed %1 -> %2, chirps=%3/%4")
                //                          .arg(currentFrameNum_)
                //                          .arg(frameNum)
                //                          .arg(currentFrameChirps_.size())
                //                          .arg(kExpectedChirpPerFrame);
                if (currentFrameChirps_.size() == kExpectedChirpPerFrame) {
                    RadarFrame frame;
                    frame.timestamp = QDateTime::currentDateTime();
                    frame.chirpCount = kExpectedChirpPerFrame;
                    frame.sampleCount = currentFrameChirps_.first().samples.size();
                    frame.realSamples.reserve(frame.chirpCount * frame.sampleCount);

                    for (int i = 0; i < kExpectedChirpPerFrame; ++i) {
                        const ChirpData &chirp = currentFrameChirps_[i];
                        frame.realSamples += chirp.samples;
                    }
                    outFrames.push_back(std::move(frame));
                    ++totalFrames_;
                    updateSpeed();
                    // qInfo().noquote() << QStringLiteral("[Parser] frame output ok, sampleCount=%1, totalFrames=%2, fps=%3")
                                            //  .arg(currentFrameChirps_.first().samples.size())
                                            //  .arg(totalFrames_)
                                            //  .arg(speedFps_, 0, 'f', 2);
                } else {
                    const int sampleCount = currentFrameChirps_.isEmpty() ? 0 : currentFrameChirps_.first().samples.size();
                    // qWarning().noquote() << QStringLiteral("[Parser] frame dropped, chirp count mismatch: %1/%2, sampleCount=%3")
                    //                             .arg(currentFrameChirps_.size())
                    //                             .arg(kExpectedChirpPerFrame)
                    //                             .arg(sampleCount);
                }
                currentFrameChirps_.clear();
                currentFrameNum_ = frameNum;
            }

            currentFrameChirps_.push_back(std::move(c1));
            currentFrameChirps_.push_back(std::move(c2));

            if (currentFrameChirps_.size() > kExpectedChirpPerFrame) {
                // Keep latest packets if frame assembly drifts.
                const int removeCount = currentFrameChirps_.size() - kExpectedChirpPerFrame;
                currentFrameChirps_.remove(0, removeCount);
                // qWarning().noquote() << QStringLiteral("[Parser] chirp overflow, trimmed=%1, keep=%2")
                //                             .arg(removeCount)
                //                             .arg(currentFrameChirps_.size());
            }
        }

        pending_.remove(0, totalLen);
    }

    return outFrames;
}

double RadarParser::parseSpeedFps() const
{
    return speedFps_;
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
