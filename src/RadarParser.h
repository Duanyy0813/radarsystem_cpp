#pragma once

#include <QByteArray>
#include <QDateTime>
#include <QElapsedTimer>
#include <QMetaType>
#include <QString>
#include <QVector>

// One doppler loop covers every virtual antenna of the fixed 3 TX x 8 RX
// array, and the frame length is a FIXED hardware property of this radar:
// every complete frame is exactly kDopplerLoops doppler loops x kVirtualRx
// virtual antennas = 3072 chirps (128 samples per chirp). The parser therefore
// does NOT learn the frame length at runtime: any group whose chirp count
// differs is a partial/corrupt frame and is dropped immediately.
namespace RadarProtocol
{
constexpr int kVirtualRx = 24;
constexpr int kDopplerLoops = 128;                       // 128 doppler loops
constexpr int kChirpsPerFrame = kDopplerLoops * kVirtualRx; // fixed 3072 chirps
}

struct RadarFrame
{
    QDateTime timestamp;
    QVector<double> realSamples;
    int chirpCount = 0;
    int sampleCount = 0;
};
Q_DECLARE_METATYPE(RadarFrame)

// Counters describing everything the parser has seen since it was created.
// They are deliberately NOT reset by reset(): the GUI shows them as a running
// diagnostic so the user can tell "no bytes / wrong framing / wrong chirp
// count" apart when no point cloud appears.
struct ParserStats
{
    qint64 bytesIn = 0;        // total bytes handed to consume()
    qint64 bagsOk = 0;         // valid ICLH...ICLT bags decoded
    qint64 badTails = 0;       // ICLH found but ICLT/length field was wrong
    qint64 badPayloads = 0;    // bag framing OK but chirp payload undecodable
    qint64 resyncBytes = 0;    // bytes discarded while searching for ICLH
    qint64 framesOut = 0;      // complete frames emitted
    qint64 framesDropped = 0;  // frameNum changed but chirp count was wrong
    int lastChirpCount = 0;    // chirps seen in the most recent completed frame
    int lastSampleCount = 0;   // samples per chirp in that frame
};

class RadarParser
{
public:
    QVector<RadarFrame> consume(const QByteArray &raw);
    double parseSpeedFps() const;

    // Drop all buffered bytes and the half-assembled frame. Called when the
    // radar leaves configuration mode and starts streaming data, so command
    // ACKs cannot contaminate the first data frame.
    void reset();

    const ParserStats &stats() const { return stats_; }

    // One-line summary of the running counters, for a persistent GUI readout.
    QString statsText() const;

    // Returns and clears the human-readable diagnostic lines accumulated since
    // the previous call. Throttled (see note() in the .cpp) so a broken stream
    // cannot flood the GUI log.
    QString takeDiagnostics();

private:
    struct ChirpData
    {
        QVector<double> samples;
        int frameNum = 0;
    };

    bool parseOuterPacket(const QByteArray &payload, ChirpData &c1, ChirpData &c2);
    bool parseOneChirp(const QByteArray &payload, int offset, ChirpData &chirp, int &nextOffset);
    void updateSpeed();
    // Examine a frame group that just ended (frameNum changed). Returns true
    // when the group holds exactly the fixed kChirpsPerFrame chirps.
    bool finishFrame(const QVector<ChirpData> &group, QVector<RadarFrame> *outFrames);
    void note(const QString &line, bool always = false);

    QByteArray pending_;
    int currentFrameNum_ = -1;
    QVector<ChirpData> currentFrameChirps_;
    qint64 totalFrames_ = 0;
    qint64 lastFrames_ = 0;
    double speedFps_ = 0.0;
    QElapsedTimer speedTimer_;
    bool warnedNoOutput_ = false;

    ParserStats stats_;
    QString diagnostics_;
    QElapsedTimer diagTimer_;
};
