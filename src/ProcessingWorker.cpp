#include "ProcessingWorker.h"

#include <QCoreApplication>
#include <QDebug>
#include <QDir>
#include <QFile>
#include <QFileInfo>
#include <QJsonDocument>
#include <QJsonObject>
#include <QPainter>
#include <algorithm>
#include <array>
#include <atomic>
#include <cmath>
#include <complex>
#include <future>
#include <limits>
#include <memory>
#include <thread>
#include <unordered_map>
#include <vector>
#include <fftw3.h>

namespace
{
using Complex = std::complex<double>;
using FftwComplex = fftw_complex;
constexpr double kPi = 3.14159265358979323846;

struct FftContext
{
    int n = 0;
    FftwComplex *inBuf = nullptr;
    FftwComplex *outBuf = nullptr;
    fftw_plan forwardPlan = nullptr;
    fftw_plan backwardPlan = nullptr;

    explicit FftContext(int len)
        : n(len)
    {
        inBuf = reinterpret_cast<FftwComplex *>(fftw_malloc(sizeof(FftwComplex) * n));
        outBuf = reinterpret_cast<FftwComplex *>(fftw_malloc(sizeof(FftwComplex) * n));
        forwardPlan = fftw_plan_dft_1d(n, inBuf, outBuf, FFTW_FORWARD, FFTW_ESTIMATE);
        backwardPlan = fftw_plan_dft_1d(n, inBuf, outBuf, FFTW_BACKWARD, FFTW_ESTIMATE);
    }

    ~FftContext()
    {
        if (forwardPlan) {
            fftw_destroy_plan(forwardPlan);
        }
        if (backwardPlan) {
            fftw_destroy_plan(backwardPlan);
        }
        if (inBuf) {
            fftw_free(inBuf);
        }
        if (outBuf) {
            fftw_free(outBuf);
        }
    }
};

FftContext &getFftContext(int n)
{
    static thread_local std::unordered_map<int, std::unique_ptr<FftContext>> contexts;
    auto it = contexts.find(n);
    if (it == contexts.end()) {
        it = contexts.emplace(n, std::make_unique<FftContext>(n)).first;
    }
    return *(it->second);
}

std::vector<double> hammingWindow(int n)
{
    std::vector<double> win(n, 1.0);
    if (n <= 1) {
        return win;
    }
    for (int i = 0; i < n; ++i) {
        win[i] = 0.54 - 0.46 * std::cos((2.0 * kPi * i) / (n - 1));
    }
    return win;
}

std::vector<double> hanningWindow(int n)
{
    std::vector<double> win(n, 1.0);
    if (n <= 1) {
        return win;
    }
    for (int i = 0; i < n; ++i) {
        win[i] = 0.5 - 0.5 * std::cos((2.0 * kPi * i) / (n - 1));
    }
    return win;
}

void fftwForward(const std::vector<Complex> &in, int outN, std::vector<Complex> &out)
{
    out.assign(outN, Complex(0.0, 0.0));
    FftContext &ctx = getFftContext(outN);
    const int copyN = std::min(static_cast<int>(in.size()), outN);
    for (int i = 0; i < copyN; ++i) {
        ctx.inBuf[i][0] = in[i].real();
        ctx.inBuf[i][1] = in[i].imag();
    }
    for (int i = copyN; i < outN; ++i) {
        ctx.inBuf[i][0] = 0.0;
        ctx.inBuf[i][1] = 0.0;
    }
    fftw_execute(ctx.forwardPlan);

    for (int i = 0; i < outN; ++i) {
        out[i] = Complex(ctx.outBuf[i][0], ctx.outBuf[i][1]);
    }
}

void fftwForwardReal(const std::vector<double> &in, int outN, std::vector<Complex> &out)
{
    out.assign(outN, Complex(0.0, 0.0));
    FftContext &ctx = getFftContext(outN);
    const int copyN = std::min(static_cast<int>(in.size()), outN);
    for (int i = 0; i < copyN; ++i) {
        ctx.inBuf[i][0] = in[i];
        ctx.inBuf[i][1] = 0.0;
    }
    for (int i = copyN; i < outN; ++i) {
        ctx.inBuf[i][0] = 0.0;
        ctx.inBuf[i][1] = 0.0;
    }
    fftw_execute(ctx.forwardPlan);

    for (int i = 0; i < outN; ++i) {
        out[i] = Complex(ctx.outBuf[i][0], ctx.outBuf[i][1]);
    }
}

std::vector<uint8_t> fastCfar2D(
    const std::vector<double> &rdNorm,
    int dopplerBins,
    int rangeBins,
    const ProcessingWorker::FastCfarConfig &config)
{
    // 2D OS-CFAR: collect training cells around CUT, select the ordered statistic,
    // and scale it by alpha to form the detection threshold.
    const int gD = std::max(0, config.guardDoppler);
    const int gR = std::max(0, config.guardRange);
    const int tD = std::max(1, config.trainDoppler);
    const int tR = std::max(1, config.trainRange);
    const double alpha = std::max(0.0, config.alpha);

    auto idx = [=](int d, int r) { return d * rangeBins + r; };
    std::vector<uint8_t> detect(dopplerBins * rangeBins, 0);

    const int outerH = 2 * (gD + tD) + 1;
    const int outerW = 2 * (gR + tR) + 1;
    const int guardH = 2 * gD + 1;
    const int guardW = 2 * gR + 1;
    const int outerCells = outerH * outerW;
    const int guardCells = guardH * guardW;
    const int trainCells = outerCells - guardCells;
    if (trainCells <= 0) {
        return detect;
    }

    const int requestedRank = config.rankIndex;
    const int rank = std::clamp(
        requestedRank >= 0 ? requestedRank : (trainCells * 3) / 4,
        0,
        trainCells - 1);
    std::vector<double> trainingCells;
    trainingCells.reserve(trainCells);

    for (int d = tD + gD; d < dopplerBins - (tD + gD); ++d) {
        for (int r = tR + gR; r < rangeBins - (tR + gR); ++r) {
            trainingCells.clear();
            for (int dd = d - (tD + gD); dd <= d + (tD + gD); ++dd) {
                for (int rr = r - (tR + gR); rr <= r + (tR + gR); ++rr) {
                    const bool inGuardD = std::abs(dd - d) <= gD;
                    const bool inGuardR = std::abs(rr - r) <= gR;
                    if (inGuardD && inGuardR) {
                        continue;
                    }
                    trainingCells.push_back(rdNorm[idx(dd, rr)]);
                }
            }

            auto nth = trainingCells.begin() + rank;
            std::nth_element(trainingCells.begin(), nth, trainingCells.end());
            const double noise = *nth;
            const double threshold = alpha * noise;
            if (rdNorm[idx(d, r)] > threshold) {
                detect[idx(d, r)] = 1;
            }
        }
    }
    return detect;
}
} // namespace

ProcessingWorker::ProcessingWorker(QObject *parent)
    : QObject(parent)
{
    fastCfarConfig_ = loadFastCfarConfig();
    init_steering();
}

void ProcessingWorker::enqueueFrame(const RadarFrame &frame)
{
    bool needSchedule = false;
    {
        QMutexLocker locker(&mutex_);
        frameQueue_.enqueue(frame);
        if (!processScheduled_) {
            processScheduled_ = true;
            needSchedule = true;
        }
    }

    if (needSchedule) {
        QMetaObject::invokeMethod(this, "processPending", Qt::QueuedConnection);
    }
}

void ProcessingWorker::processPending()
{
    static std::atomic<qint64> nextSequence{1};

    RadarFrame frame;
    {
        QMutexLocker locker(&mutex_);
        if (frameQueue_.isEmpty()) {
            processScheduled_ = false;
            return;
        }
        // Real-time first: drop old frames, keep latest.
        while (frameQueue_.size() > 1) {
            frameQueue_.dequeue();
        }
        frame = frameQueue_.dequeue();
    }

    if (frame.realSamples.isEmpty()) {
        processScheduled_ = false;
        return;
    }
    std::vector<uint8_t> detect;
    std::vector<Complex> dopplerCube;
    std::vector<double> rdNorm;
    const QImage rawRd = buildRdImage(frame, &detect, &dopplerCube, &rdNorm);
    PointCloudFrame pointCloud;
    pointCloud.sequence = nextSequence.fetch_add(1, std::memory_order_relaxed);
    pointCloud.timestamp = frame.timestamp;
    pointCloud.chirpCount = frame.chirpCount;
    pointCloud.sampleCount = frame.sampleCount;
    std::vector<uint8_t> selectedDetect;
    const QImage xy = buildXYCloudImage(detect, dopplerCube, 128, 128, 24, &pointCloud, &selectedDetect);
    QImage rd = rawRd;
    if (rdNorm.size() == detect.size() && selectedDetect.size() == detect.size()) {
        rd = renderRdImage(rdNorm, selectedDetect, 128, 128);
    }
    emit pointCloudReady(pointCloud);
    emit frameProcessed(pointCloud.points.size(), rd, xy);

    bool needsContinue = false;
    {
        QMutexLocker locker(&mutex_);
        needsContinue = !frameQueue_.isEmpty();
        if (!needsContinue) {
            processScheduled_ = false;
        }
    }
    if (needsContinue) {
        QMetaObject::invokeMethod(this, "processPending", Qt::QueuedConnection);
    }
}

QImage ProcessingWorker::buildRdImage(
    const RadarFrame &frame,
    std::vector<uint8_t> *outDetect,
    std::vector<Complex> *outDopplerCube,
    std::vector<double> *outRdNorm) const
{
    constexpr int kDoppler = 128;
    constexpr int kVirtualRx = 24;
    constexpr int kRangeSamples = 128;
    constexpr int kRangeFft = 256;
    constexpr int kRangeBins = 128;
    constexpr int kNeedChirps = kDoppler * kVirtualRx;

    if (frame.chirpCount < kNeedChirps || frame.sampleCount < kRangeSamples) {
        QImage debugImg(640, 320, QImage::Format_RGB32);
        debugImg.fill(qRgb(30, 10, 10));
        QPainter p(&debugImg);
        p.setPen(Qt::white);
        p.drawText(20, 40, QStringLiteral("Invalid frame for range profile"));
        p.drawText(20, 70, QStringLiteral("chirpCount=%1 need=%2").arg(frame.chirpCount).arg(kNeedChirps));
        p.drawText(20, 100, QStringLiteral("sampleCount=%1 need=%2").arg(frame.sampleCount).arg(kRangeSamples));
        p.end();
        static int invalidLogCounter = 0;
        ++invalidLogCounter;
        if ((invalidLogCounter % 100) == 1) {
            qWarning().noquote() << QStringLiteral("[RangeProfile] invalid frame: chirpCount=%1/%2 sampleCount=%3/%4 (log throttled)")
                                        .arg(frame.chirpCount)
                                        .arg(kNeedChirps)
                                        .arg(frame.sampleCount)
                                        .arg(kRangeSamples);
        }
        if (outRdNorm) {
            outRdNorm->clear();
        }
        return debugImg;
    }

    // Python-equivalent pipeline:
    // chirps_data.reshape(128,24,128)
    // * range_win
    // rangeFFT = fft(..., n=256, axis=-1)[:,:,:128]
    // rangeFFT -= mean(rangeFFT, axis=0, keepdims=True)
    // * doppler_win
    // dopplerFFT = fftshift(fft(rangeFFT, axis=0, n=128), axes=0)
    // RDmap = sum(abs(dopplerFFT)^2, axis=1)
    // RDmap /= max(RDmap)
    // static const std::vector<float> rangeWin = hammingWindow(kRangeSamples);
    // static const std::vector<float> dopplerWin = hammingWindow(kDoppler);
    static const std::vector<double> rangeWin = hanningWindow(kRangeSamples);
    static const std::vector<double> dopplerWin = hanningWindow(kDoppler);
    std::vector<Complex> rangeFft(kDoppler * kVirtualRx * kRangeBins, Complex(0.0, 0.0));
    auto rfIndex = [=](int d, int vr, int r) {
        return ((d * kVirtualRx + vr) * kRangeBins + r);
    };

    std::vector<double> realIn(kRangeSamples, 0.0);
    std::vector<Complex> fft(kRangeFft, Complex(0.0, 0.0));

    // Range FFT for each pulse and virtual channel.
    for (int d = 0; d < kDoppler; ++d) {
        for (int vr = 0; vr < kVirtualRx; ++vr) {
            const int chirpIdx = d * kVirtualRx + vr;
            std::fill(realIn.begin(), realIn.end(), 0.0);
            for (int s = 0; s < kRangeSamples; ++s) {
                const int idx = chirpIdx * frame.sampleCount + s;
                if (idx >= frame.realSamples.size()) {
                    continue;
                }
                realIn[s] = frame.realSamples[idx] * rangeWin[s];
            }
            fftwForwardReal(realIn, kRangeFft, fft);
            for (int r = 0; r < kRangeBins; ++r) {
                rangeFft[rfIndex(d, vr, r)] = fft[r];
            }
        }
    }

    // Remove slow-time mean per [virtualRx, rangeBin].
    for (int vr = 0; vr < kVirtualRx; ++vr) {
        for (int r = 0; r < kRangeBins; ++r) {
            Complex mean(0.0, 0.0);
            for (int d = 0; d < kDoppler; ++d) {
                mean += rangeFft[rfIndex(d, vr, r)];
            }
            mean /= static_cast<double>(kDoppler);
            for (int d = 0; d < kDoppler; ++d) {
                rangeFft[rfIndex(d, vr, r)] = (rangeFft[rfIndex(d, vr, r)] - mean) * dopplerWin[d];
            }
        }
    }

    // Doppler FFT along pulse axis and fftshift.
    std::vector<double> rdMap(kDoppler * kRangeBins, 0.0);
    auto rdIndex = [=](int d, int r) { return d * kRangeBins + r; };
    auto dcIndex = [=](int d, int vr, int r) { return ((d * kVirtualRx + vr) * kRangeBins + r); };
    std::vector<Complex> dopplerCube(kDoppler * kVirtualRx * kRangeBins, Complex(0.0, 0.0));
    double maxVal = 1e-12;
    std::vector<Complex> dopplerIn(kDoppler, Complex(0.0, 0.0));
    std::vector<Complex> dopplerOut(kDoppler, Complex(0.0, 0.0));
    constexpr int kTx = 3;
    constexpr int kRx = 8;
    for (int vr = 0; vr < kVirtualRx; ++vr) {
        const int tx = vr / kRx;
        for (int r = 0; r < kRangeBins; ++r) {
            for (int d = 0; d < kDoppler; ++d) {
                dopplerIn[d] = rangeFft[rfIndex(d, vr, r)];
            }
            fftwForward(dopplerIn, kDoppler, dopplerOut);
            for (int d = 0; d < kDoppler; ++d) {
                const int shiftD = (d + kDoppler / 2) % kDoppler;
                Complex compensated = dopplerOut[d];
                if (tx > 0) {
                    const double phase = -2.0 * kPi * (shiftD - kDoppler / 2.0) / kDoppler / kTx * static_cast<double>(tx);
                    const Complex factor(std::cos(phase), std::sin(phase));
                    compensated *= factor;
                }
                dopplerCube[dcIndex(shiftD, vr, r)] = compensated;
                const float p = std::norm(compensated);
                rdMap[rdIndex(shiftD, r)] += p;
                maxVal = std::max(maxVal, rdMap[rdIndex(shiftD, r)]);
            }
        }
    }

    if (!std::isfinite(maxVal) || maxVal <= 0.0) {
        QImage debugImg(640, 320, QImage::Format_RGB32);
        debugImg.fill(qRgb(40, 0, 0));
        QPainter p(&debugImg);
        p.setPen(Qt::white);
        p.drawText(20, 40, QStringLiteral("Invalid RD magnitude"));
        p.drawText(20, 70, QStringLiteral("maxAccum=%1").arg(maxVal, 0, 'e', 3));
        p.end();
        if (outRdNorm) {
            outRdNorm->clear();
        }
        return debugImg;
    }

    // Normalize to [0,1] exactly like Python RDmap = RDmap / np.max(RDmap).
    std::vector<double> rdNorm(kDoppler * kRangeBins, 0.0);
    for (int d = 0; d < kDoppler; ++d) {
        for (int r = 0; r < kRangeBins; ++r) {
            rdNorm[rdIndex(d, r)] = std::clamp(rdMap[rdIndex(d, r)] / maxVal, 0.0, 1.0);
        }
    }

    const std::vector<uint8_t> detect = fastCfar2D(rdNorm, kDoppler, kRangeBins, fastCfarConfig_);
    if (outDetect) {
        *outDetect = detect;
    }
    if (outDopplerCube) {
        *outDopplerCube = std::move(dopplerCube);
    }
    if (outRdNorm) {
        *outRdNorm = rdNorm;
    }

    return renderRdImage(rdNorm, detect, kDoppler, kRangeBins);
}

QImage ProcessingWorker::renderRdImage(
    const std::vector<double> &rdNorm,
    const std::vector<uint8_t> &detect,
    int dopplerBins,
    int rangeBins) const
{
    QImage img(rangeBins, dopplerBins, QImage::Format_RGB32);
    auto rdIndex = [=](int d, int r) { return d * rangeBins + r; };
    for (int d = 0; d < dopplerBins; ++d) {
        for (int r = 0; r < rangeBins; ++r) {
            const float v = rdNorm[rdIndex(d, r)];
            // Jet colormap: blue->cyan->yellow->red
            const float four = 4.0f * v;
            const double rf = std::clamp(std::min(four - 1.5, -four + 4.5), 0.0, 1.0);
            const double gf = std::clamp(std::min(four - 0.5, -four + 3.5), 0.0, 1.0);
            const double bf = std::clamp(std::min(four + 0.5, -four + 2.5), 0.0, 1.0);
            if (detect[rdIndex(d, r)] != 0) {
                img.setPixel(r, d, qRgb(255, 30, 30));
            } else {
                img.setPixel(r, d, qRgb(static_cast<int>(255.0 * rf),
                                        static_cast<int>(255.0 * gf),
                                        static_cast<int>(255.0 * bf)));
            }
        }
    }
    return img;
}
void ProcessingWorker::init_steering()
{
    static const std::array<std::array<double, 2>, 8> rxBase = {{
        {{0, 0}}, {{-1, 0}}, {{0, 1}}, {{-1, 1}},
        {{2, -2}}, {{1, -2}}, {{2, -1}}, {{1, -1}}
    }};
    static const std::array<std::array<double, 2>, 3> txBase = {{
        {{0, 0}}, {{0, -2}}, {{2, 0}}
    }};
    static const std::array<std::array<double, 2>, 24> virtualPos = [] {
        std::array<std::array<double, 2>, 24> vp{};
        int k = 0;
        for (int i = 0; i < 3; ++i) {
            for (int j = 0; j < 8; ++j) {
                vp[k][0] = txBase[i][0] + rxBase[j][0];
                vp[k][1] = txBase[i][1] + rxBase[j][1];
                ++k;
            }
        }
        return vp;
    }();
    constexpr double dim = 0.5;
    constexpr int searchAngle = 70;
    constexpr int angleStep = 3; // coarser search for real-time speed
    constexpr int gridN = (searchAngle * 2 / angleStep) + 1;
    static const std::vector<Complex> steering = [] {
        std::vector<Complex> sv(gridN * gridN * 24, Complex(0.0, 0.0));
        auto sIdx = [](int i, int j, int n) { return ((i * gridN + j) * 24 + n); };
        for (int i = 0; i < gridN; ++i) {
            const double theta = (-searchAngle + i * angleStep) * static_cast<double>(M_PI) / 180.0;
            for (int j = 0; j < gridN; ++j) {
                const double phi = (-searchAngle + j * angleStep) * static_cast<double>(M_PI) / 180.0;
                for (int n = 0; n < 24; ++n) {
                    const float phase = virtualPos[n][0] * std::sin(theta) * std::cos(phi) + virtualPos[n][1] * std::sin(phi);
                    const double a = 2.0 * M_PI * dim * phase;
                    sv[sIdx(i, j, n)] = Complex(std::cos(a), std::sin(a));
                }
            }
        }
        return sv;
    }();
    this->steering = steering;

    
}

ProcessingWorker::FastCfarConfig ProcessingWorker::loadFastCfarConfig() const
{
    FastCfarConfig config;

    const QString appDir = QCoreApplication::applicationDirPath();
    const QStringList candidates = {
        QDir(appDir).filePath(QStringLiteral("fastcfar.json")),
        QDir(appDir).filePath(QStringLiteral("config/fastcfar.json")),
        QDir::current().filePath(QStringLiteral("fastcfar.json")),
        QDir::current().filePath(QStringLiteral("config/fastcfar.json"))
    };

    QString configPath;
    for (const QString &candidate : candidates) {
        if (QFileInfo::exists(candidate)) {
            configPath = candidate;
            break;
        }
    }

    if (configPath.isEmpty()) {
        qWarning().noquote() << QStringLiteral("[CFAR] config file not found, using defaults");
        return config;
    }

    QFile file(configPath);
    if (!file.open(QIODevice::ReadOnly)) {
        qWarning().noquote() << QStringLiteral("[CFAR] failed to open %1, using defaults").arg(configPath);
        return config;
    }

    QJsonParseError parseError;
    const QJsonDocument document = QJsonDocument::fromJson(file.readAll(), &parseError);
    if (parseError.error != QJsonParseError::NoError || !document.isObject()) {
        qWarning().noquote()
            << QStringLiteral("[CFAR] invalid JSON in %1 (%2), using defaults")
                   .arg(configPath, parseError.errorString());
        return config;
    }

    const QJsonObject root = document.object();
    config.guardDoppler = std::max(0, root.value(QStringLiteral("guard_doppler")).toInt(config.guardDoppler));
    config.guardRange = std::max(0, root.value(QStringLiteral("guard_range")).toInt(config.guardRange));
    config.trainDoppler = std::max(1, root.value(QStringLiteral("train_doppler")).toInt(config.trainDoppler));
    config.trainRange = std::max(1, root.value(QStringLiteral("train_range")).toInt(config.trainRange));
    config.rankIndex = root.value(QStringLiteral("rank_index")).toInt(config.rankIndex);
    config.alpha = std::max(0.0, static_cast<double>(root.value(QStringLiteral("alpha")).toDouble(config.alpha)));

    qInfo().noquote()
        << QStringLiteral("[CFAR] loaded %1 guard=(%2,%3) train=(%4,%5) rank=%6 alpha=%7")
               .arg(configPath)
               .arg(config.guardDoppler)
               .arg(config.guardRange)
               .arg(config.trainDoppler)
               .arg(config.trainRange)
               .arg(config.rankIndex)
               .arg(config.alpha);
    return config;
}
QImage ProcessingWorker::buildXYCloudImage(
    const std::vector<uint8_t> &detect,
    const std::vector<Complex> &dopplerCube,
    int dopplerBins,
    int rangeBins,
    int virtualRx,
    PointCloudFrame *outPointCloud,
    std::vector<uint8_t> *outSelectedDetect) const
{
    QImage img(640, 640, QImage::Format_RGB32);
    img.fill(qRgb(255, 255, 255));
    QPainter p(&img);
    p.setRenderHint(QPainter::Antialiasing, true);
    p.setPen(QPen(QColor(100, 100, 90), 1));
    p.drawRect(39, 39, 560, 560);
    p.drawLine(320, 40, 320, 599);
    p.drawLine(40, 320, 599, 320);

    auto idx = [=](int d, int r) { return d * rangeBins + r; };
    auto dcIndex = [=](int d, int vr, int r) { return ((d * virtualRx + vr) * rangeBins + r); };
    if (outSelectedDetect) {
        outSelectedDetect->assign(detect.size(), 0);
    }
    if (detect.empty() || dopplerCube.empty()) {
        p.setPen(QPen(QColor(50, 50, 50), 1));
        p.drawText(45, 30, QStringLiteral("2D XY Cloud (no detections)"));
        p.end();
        return img;
    }
    constexpr float dim = 0.5f;
    constexpr int searchAngle = 70;
    constexpr int angleStep = 3; // coarser search for real-time speed
    constexpr int gridN = (searchAngle * 2 / angleStep) + 1;

    constexpr double rRes = 0.08;
    constexpr double vRes = 0.07;
    constexpr double maxRange = 128*rRes;
    auto sIdx = [](int i, int j, int n) { return ((i * gridN + j) * 24 + n); };
    struct DetectionCell { int d; int r; };
    std::vector<DetectionCell> candidates;
    candidates.reserve(dopplerBins * rangeBins);
    for (int d = 0; d < dopplerBins; ++d) {
        for (int r = 0; r < rangeBins; ++r) {
            if (detect[idx(d, r)] != 0) {
                candidates.push_back({d, r});
            }
        }
    }

    struct RenderPoint {
        int d;
        int r;
        int px;
        int py;
        int speedColor;
        PointCloudPoint point;
    };
    const unsigned hw = std::max(1u, std::thread::hardware_concurrency());
    const int threadCount = std::min<int>(static_cast<int>(hw), 6);
    const int chunk = std::max(1, static_cast<int>(candidates.size()) / threadCount);
    std::vector<std::future<std::vector<RenderPoint>>> futures;
    futures.reserve(threadCount);

    for (int t = 0; t < threadCount; ++t) {
        const int begin = t * chunk;
        const int end = (t == threadCount - 1) ? static_cast<int>(candidates.size()) : std::min<int>(static_cast<int>(candidates.size()), begin + chunk);
        if (begin >= end) {
            continue;
        }
        futures.push_back(std::async(std::launch::async, [=, &candidates, &dopplerCube]() {
            std::vector<RenderPoint> out;
            out.reserve(end - begin);
            for (int ci = begin; ci < end; ++ci) {
                const int d = candidates[ci].d;
                const int r = candidates[ci].r;
                std::array<Complex, 24> ant{};
                for (int n = 0; n < 24; ++n) {
                    ant[n] = dopplerCube[dcIndex(d, n, r)];
                }

                float bestPower = -1.0;
                int bestI = 0;
                int bestJ = 0;
                for (int i = 0; i < gridN; ++i) {
                    for (int j = 0; j < gridN; ++j) {
                        Complex sum(0.0f, 0.0f);
                        for (int n = 0; n < 24; ++n) {
                            sum += std::conj(steering[sIdx(i, j, n)]) * ant[n];
                        }
                        const float pwr = std::norm(sum);
                        if (pwr > bestPower) {
                            bestPower = pwr;
                            bestI = i;
                            bestJ = j;
                        }
                    }
                }
                
                const double rr = r * rRes;
                const double v = (d - 64.0) * vRes;
                const double azi = (-searchAngle + bestI * angleStep) * static_cast<double>(M_PI) / 180.0;
                const double ele = (-searchAngle + bestJ * angleStep) * static_cast<double>(M_PI) / 180.0;
                // 去除边缘角度 abs(俯仰) or abs(俯仰) > 60 不计算点
                if (std::abs(azi * 180.0 / M_PI) >= 65.0 || 
                    std::abs(ele * 180.0 / M_PI) >= 65.0 ||
                    v == 0) {
                    continue;
                }
                
                const float x = rr * std::sin(azi);
                const float y = rr * std::sin(ele) * std::cos(azi);
                const float z = rr * std::cos(ele) * std::cos(azi);
                const float nx = std::clamp(x / maxRange, -1.0, 1.0);
                const float ny = std::clamp(y / maxRange, -1.0, 1.0);
                const int px = 320 + static_cast<int>(nx * 270.0f);
                const int py = 320 - static_cast<int>(ny * 270.0f);
                const int speedColor = static_cast<int>(std::clamp((v + 64.0) / 128.0, 0.0, 1.0) * 255.0);
                PointCloudPoint point;
                point.x = x;
                point.y = y;
                point.z = z;
                point.velocity = v;
                point.intensity = bestPower;
                point.rangeBin = r;
                point.dopplerBin = d;
                out.push_back({d, r, px, py, speedColor, point});
            }
            return out;
        }));
    }

    p.setPen(QPen(QColor(60, 230, 255), 5));
    int plotted = 0;
    for (auto &f : futures) {
        const std::vector<RenderPoint> pts = f.get();
        for (const RenderPoint &pt : pts) {
            p.setPen(QPen(QColor(255 - pt.speedColor, 80, pt.speedColor), 3));
            p.setBrush(p.pen().color());
            p.drawEllipse(QPointF(pt.px, pt.py), 2, 2); 
            if (outSelectedDetect) {
                (*outSelectedDetect)[idx(pt.d, pt.r)] = 1;
            }
            if (outPointCloud) {
                outPointCloud->points.push_back(pt.point);
            }
            ++plotted;
        }
    }
    return img;
}
