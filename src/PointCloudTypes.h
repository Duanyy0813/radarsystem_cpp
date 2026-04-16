#pragma once

#include <QDateTime>
#include <QMetaType>
#include <QVector>

struct PointCloudPoint
{
    float x = 0.0f;
    float y = 0.0f;
    float z = 0.0f;
    float velocity = 0.0f;
    float intensity = 0.0f;
    int rangeBin = 0;
    int dopplerBin = 0;
};
Q_DECLARE_METATYPE(PointCloudPoint)

struct PointCloudFrame
{
    qint64 sequence = 0;
    QDateTime timestamp;
    int chirpCount = 0;
    int sampleCount = 0;
    QVector<PointCloudPoint> points;
};
Q_DECLARE_METATYPE(PointCloudFrame)
