#pragma once

#include <QByteArray>
#include <QDateTime>
#include <QElapsedTimer>
#include <QMetaType>
#include <QString>
#include <QVector>

#include "DataArrival.h"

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
    // 该帧原始数据被主机接收完成的时刻（不是解析出这一帧的时刻）。
    // 取值方式见 DataArrival.h：按帧尾字节落在哪个串口批次，取该批的到达戳。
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
    // marks: 本批 raw 里各子批的到达时刻（相对于 raw 起点）。解析器据此给
    // 每帧取「帧尾字节被主机接收的时刻」作为 timestamp；为空时回退到当前时刻
    // （测试程序、回放等没有真实到达时刻的场合）。
    QVector<RadarFrame> consume(const QByteArray &raw, const QVector<ArrivalMark> &marks = {});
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
    // 一个 chirp 在 payload 里的解码结果（只记指针，不拷贝数据）
    struct ChirpView
    {
        const char *samples = nullptr; // 指向大端 int16 采样区
        int sampleNum = 0;
        int frameNum = 0;
        int nextOffset = 0;
    };

    bool decodeChirp(const char *payload, int payloadSize, int offset, ChirpView *out) const;
    // 把解码好的 chirp 直接追加进连续采样缓冲
    void appendChirp(const ChirpView &chirp);
    void updateSpeed();
    // 检查累积缓冲是否恰为一整帧；凑齐则输出，否则记一次 framesDropped。
    // frameEndGlobalPos 是该帧最后一个字节在整条数据流里的绝对偏移，用来查到达时刻。
    bool finishFrame(QVector<RadarFrame> *outFrames, qint64 frameEndGlobalPos);
    void resetFrameAccumulator();
    void note(const QString &line, bool always = false);

    // pending_ 的首字节在整条数据流里的绝对偏移
    qint64 pendingStartGlobal() const { return streamOffset_ - pending_.size(); }
    // 查「绝对偏移 pos 这个字节是在哪个批次里被收到的」对应的墙钟毫秒。
    qint64 arrivalMsForGlobal(qint64 globalPos) const;
    // 丢掉已经解析完的到达标记，只留一条兜底（避免标记列表无限增长）
    void pruneArrivalMarks(qint64 consumedGlobal);

    // 接收缓冲。consume() 用读游标推进，整轮解析结束后才统一丢弃已消费前缀，
    // 不再每解析出一个小包就 memmove 一次剩余数据。
    QByteArray pending_;

    // 已交给 consume() 的总字节数：pendingStartGlobal() 用它换算 pending_ 内
    // 的下标到整条数据流的绝对偏移。
    qint64 streamOffset_ = 0;
    // (绝对偏移上界, 到达时刻)，按偏移递增。只保留尚未解析完的那一段。
    QVector<ArrivalMark> arrivalMarks_;

    // 当前帧的连续采样（chirp 首尾相接），以及其 chirp 数。
    // 原来每个 chirp 都是独立的 QVector<double>，一帧 3072 个小块，
    // 分配/释放各 3072 次，最后还要逐块拼进整帧缓冲；这里一帧只有一块。
    QVector<double> frameSamples_;
    int frameChirpCount_ = 0;
    int frameSampleCount_ = 0;      // 本帧每 chirp 采样数（0 = 还没见过）
    bool frameSampleMismatch_ = false; // 帧内出现不同采样数的 chirp
    int frameMismatchSamples_ = 0;     // 用于诊断文本

    int currentFrameNum_ = -1;
    qint64 totalFrames_ = 0;
    qint64 lastFrames_ = 0;
    double speedFps_ = 0.0;
    QElapsedTimer speedTimer_;
    bool warnedNoOutput_ = false;

    ParserStats stats_;
    QString diagnostics_;
    QElapsedTimer diagTimer_;
};
