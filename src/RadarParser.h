#pragma once

#include <QByteArray>
#include <QDateTime>
#include <QElapsedTimer>
#include <QMetaType>
#include <QVector>


struct RadarFrame
{
    QDateTime timestamp;
    QVector<double> realSamples;
    int chirpCount = 0;
    int sampleCount = 0;
};
Q_DECLARE_METATYPE(RadarFrame)

class RadarParser
{
public:
    QVector<RadarFrame> consume(const QByteArray &raw);
    double parseSpeedFps() const;

private:
    struct ChirpData
    {
        QVector<double> samples;
        int frameNum = 0;
    };

    bool parseOuterPacket(const QByteArray &payload, ChirpData &c1, ChirpData &c2);
    bool parseOneChirp(const QByteArray &payload, int offset, ChirpData &chirp, int &nextOffset);
    void updateSpeed();

    QByteArray pending_;
    int currentFrameNum_ = -1;
    QVector<ChirpData> currentFrameChirps_;
    qint64 totalFrames_ = 0;
    qint64 lastFrames_ = 0;
    double speedFps_ = 0.0;
    QElapsedTimer speedTimer_;
};
