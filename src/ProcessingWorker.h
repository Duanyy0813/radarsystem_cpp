#pragma once

#include <QObject>
#include <QImage>
#include <QMutex>
#include <QQueue>
#include <complex>
#include <vector>

#include "PointCloudTypes.h"
#include "RadarParser.h"

class QTimer;

class ProcessingWorker : public QObject
{
    Q_OBJECT

public:
    explicit ProcessingWorker(QObject *parent = nullptr);

public slots:
    void enqueueFrame(const RadarFrame &frame);
    void processPending();

signals:
    void frameProcessed(int chirpCount, const QImage &rdImage, const QImage &xyCloudImage);
    void pointCloudReady(const PointCloudFrame &frame);

private:
    QImage buildRdImage(
        const RadarFrame &frame,
        std::vector<uint8_t> *outDetect = nullptr,
        std::vector<std::complex<float>> *outDopplerCube = nullptr,
        std::vector<float> *outRdNorm = nullptr) const;
    QImage renderRdImage(
        const std::vector<float> &rdNorm,
        const std::vector<uint8_t> &detect,
        int dopplerBins,
        int rangeBins) const;
    QImage buildXYCloudImage(
        const std::vector<uint8_t> &detect,
        const std::vector<std::complex<float>> &dopplerCube,
        int dopplerBins,
        int rangeBins,
        int virtualRx,
        PointCloudFrame *outPointCloud = nullptr,
        std::vector<uint8_t> *outSelectedDetect = nullptr) const;
    
    QMutex mutex_;
    QQueue<RadarFrame> frameQueue_;

    void init_steering();
    std::vector<std::complex<float>> steering;

};
