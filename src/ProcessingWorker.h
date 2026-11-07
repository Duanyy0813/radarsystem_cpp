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
    struct FastCfarConfig
    {
        int guardDoppler = 5;
        int guardRange = 3;
        int trainDoppler = 5;
        int trainRange = 5;
        int rankIndex = -1;
        double alpha = 12.0;
    };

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
        std::vector<std::complex<double>> *outDopplerCube = nullptr,
        std::vector<double> *outRdNorm = nullptr) const;
    QImage renderRdImage(
        const std::vector<double> &rdNorm,
        const std::vector<uint8_t> &detect,
        int dopplerBins,
        int rangeBins) const;
    QImage buildXYCloudImage(
        const std::vector<uint8_t> &detect,
        const std::vector<std::complex<double>> &dopplerCube,
        int dopplerBins,
        int rangeBins,
        int virtualRx,
        PointCloudFrame *outPointCloud = nullptr,
        std::vector<uint8_t> *outSelectedDetect = nullptr) const;
    
    QMutex mutex_;
    QQueue<RadarFrame> frameQueue_;
    FastCfarConfig fastCfarConfig_;
    bool processScheduled_ = false;

    void init_steering();
    FastCfarConfig loadFastCfarConfig() const;
    std::vector<std::complex<double>> steering;

};
