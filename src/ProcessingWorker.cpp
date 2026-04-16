#include "ProcessingWorker.h"

#include <QDebug>
#include <QPainter>
#include <QTimer>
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
using Complex = std::complex<float>;
using FftwComplex = fftwf_complex;
constexpr float kPi = 3.14159265358979323846f;

struct FftContext
{
    int n = 0;
    FftwComplex *inBuf = nullptr;
    FftwComplex *outBuf = nullptr;
    fftwf_plan forwardPlan = nullptr;
    fftwf_plan backwardPlan = nullptr;

    explicit FftContext(int len)
        : n(len)
    {
        inBuf = reinterpret_cast<FftwComplex *>(fftwf_malloc(sizeof(FftwComplex) * n));
        outBuf = reinterpret_cast<FftwComplex *>(fftwf_malloc(sizeof(FftwComplex) * n));
        forwardPlan = fftwf_plan_dft_1d(n, inBuf, outBuf, FFTW_FORWARD, FFTW_ESTIMATE);
        backwardPlan = fftwf_plan_dft_1d(n, inBuf, outBuf, FFTW_BACKWARD, FFTW_ESTIMATE);
    }

    ~FftContext()
    {
        if (forwardPlan) {
            fftwf_destroy_plan(forwardPlan);
        }
        if (backwardPlan) {
            fftwf_destroy_plan(backwardPlan);
        }
        if (inBuf) {
            fftwf_free(inBuf);
        }
        if (outBuf) {
            fftwf_free(outBuf);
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

std::vector<float> hammingWindow(int n)
{
    std::vector<float> win(n, 1.0f);
    if (n <= 1) {
        return win;
    }
    for (int i = 0; i < n; ++i) {
        win[i] = 0.54f - 0.46f * std::cos((2.0f * kPi * i) / (n - 1));
    }
    return win;
}

std::vector<Complex> fftwForward(const std::vector<Complex> &in, int outN)
{
    std::vector<Complex> out(outN, Complex(0.0f, 0.0f));
    FftContext &ctx = getFftContext(outN);
    const int copyN = std::min(static_cast<int>(in.size()), outN);
    for (int i = 0; i < copyN; ++i) {
        ctx.inBuf[i][0] = in[i].real();
        ctx.inBuf[i][1] = in[i].imag();
    }
    for (int i = copyN; i < outN; ++i) {
        ctx.inBuf[i][0] = 0.0f;
        ctx.inBuf[i][1] = 0.0f;
    }
    fftwf_execute(ctx.forwardPlan);

    for (int i = 0; i < outN; ++i) {
        out[i] = Complex(ctx.outBuf[i][0], ctx.outBuf[i][1]);
    }
    return out;
}

std::vector<Complex> fftwInverse(const std::vector<Complex> &in)
{
    const int n = static_cast<int>(in.size());
    std::vector<Complex> out(n, Complex(0.0f, 0.0f));
    if (n == 0) {
        return out;
    }

    FftContext &ctx = getFftContext(n);
    for (int i = 0; i < n; ++i) {
        ctx.inBuf[i][0] = in[i].real();
        ctx.inBuf[i][1] = in[i].imag();
    }
    fftwf_execute(ctx.backwardPlan);

    const float scale = 1.0f / static_cast<float>(n);
    for (int i = 0; i < n; ++i) {
        out[i] = Complex(ctx.outBuf[i][0] * scale, ctx.outBuf[i][1] * scale);
    }
    return out;
}

std::vector<Complex> hilbertAnalytic(const std::vector<float> &real)
{
    const int n = static_cast<int>(real.size());
    std::vector<Complex> x(n, Complex(0.0f, 0.0f));
    for (int i = 0; i < n; ++i) {
        x[i] = Complex(real[i], 0.0f);
    }

    std::vector<Complex> X = fftwForward(x, n);
    if (n > 0) {
        // Frequency-domain Hilbert filter to construct analytic signal.
        // H[0] = 1, H[n/2] = 1 (if even), H[1..n/2-1] = 2, negatives = 0.
        if ((n % 2) == 0) {
            for (int k = 1; k < n / 2; ++k) {
                X[k] *= 2.0f;
            }
            for (int k = n / 2 + 1; k < n; ++k) {
                X[k] = Complex(0.0f, 0.0f);
            }
        } else {
            for (int k = 1; k <= (n - 1) / 2; ++k) {
                X[k] *= 2.0f;
            }
            for (int k = (n + 1) / 2; k < n; ++k) {
                X[k] = Complex(0.0f, 0.0f);
            }
        }
    }
    return fftwInverse(X);
}

std::vector<uint8_t> fastCfar2D(const std::vector<float> &rdNorm, int dopplerBins, int rangeBins)
{
    // Fast 2D CA-CFAR using integral image (summed-area table).
    // This replaces per-cell sorting in OS-CFAR to recover real-time throughput.
    constexpr int gD = 3;
    constexpr int gR = 3;
    constexpr int tD = 5;
    constexpr int tR = 5;
    constexpr float alpha = 18.0f;

    auto idx = [=](int d, int r) { return d * rangeBins + r; };
    std::vector<uint8_t> detect(dopplerBins * rangeBins, 0);

    const int satW = rangeBins + 1;
    const int satH = dopplerBins + 1;
    std::vector<float> sat(satW * satH, 0.0f);
    auto satIdx = [=](int y, int x) { return y * satW + x; };

    for (int d = 1; d <= dopplerBins; ++d) {
        float rowAcc = 0.0f;
        for (int r = 1; r <= rangeBins; ++r) {
            rowAcc += rdNorm[idx(d - 1, r - 1)];
            sat[satIdx(d, r)] = sat[satIdx(d - 1, r)] + rowAcc;
        }
    }

    auto rectSum = [&](int d0, int r0, int d1, int r1) -> float {
        // inclusive bounds in RD coordinates
        const int y0 = d0 + 1;
        const int x0 = r0 + 1;
        const int y1 = d1 + 1;
        const int x1 = r1 + 1;
        return sat[satIdx(y1, x1)] - sat[satIdx(y0 - 1, x1)] - sat[satIdx(y1, x0 - 1)] + sat[satIdx(y0 - 1, x0 - 1)];
    };

    const int outerH = 2 * (gD + tD) + 1;
    const int outerW = 2 * (gR + tR) + 1;
    const int guardH = 2 * gD + 1;
    const int guardW = 2 * gR + 1;
    const int outerCells = outerH * outerW;
    const int guardCells = guardH * guardW;
    const int trainCells = outerCells - guardCells;

    for (int d = tD + gD; d < dopplerBins - (tD + gD); ++d) {
        for (int r = tR + gR; r < rangeBins - (tR + gR); ++r) {
            const int od0 = d - (tD + gD);
            const int or0 = r - (tR + gR);
            const int od1 = d + (tD + gD);
            const int or1 = r + (tR + gR);

            const int gd0 = d - gD;
            const int gr0 = r - gR;
            const int gd1 = d + gD;
            const int gr1 = r + gR;

            const float outerSum = rectSum(od0, or0, od1, or1);
            const float guardSum = rectSum(gd0, gr0, gd1, gr1);
            const float noise = (outerSum - guardSum) / static_cast<float>(trainCells);
            const float threshold = alpha * noise;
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
    auto *timer = new QTimer(this);
    connect(timer, &QTimer::timeout, this, &ProcessingWorker::processPending);
    timer->start(5);
    init_steering();
}

void ProcessingWorker::enqueueFrame(const RadarFrame &frame)
{
    QMutexLocker locker(&mutex_);
    frameQueue_.enqueue(frame);
}

void ProcessingWorker::processPending()
{
    static std::atomic<qint64> nextSequence{1};

    RadarFrame frame;
    {
        QMutexLocker locker(&mutex_);
        if (frameQueue_.isEmpty()) {
            return;
        }
        // Real-time first: drop old frames, keep latest.
        while (frameQueue_.size() > 1) {
            frameQueue_.dequeue();
        }
        frame = frameQueue_.dequeue();
    }

    if (frame.realSamples.isEmpty()) {
        return;
    }
    std::vector<uint8_t> detect;
    std::vector<Complex> dopplerCube;
    std::vector<float> rdNorm;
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
}

QImage ProcessingWorker::buildRdImage(
    const RadarFrame &frame,
    std::vector<uint8_t> *outDetect,
    std::vector<Complex> *outDopplerCube,
    std::vector<float> *outRdNorm) const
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
    static const std::vector<float> rangeWin = hammingWindow(kRangeSamples);
    static const std::vector<float> dopplerWin = hammingWindow(kDoppler);
    std::vector<Complex> rangeFft(kDoppler * kVirtualRx * kRangeBins, Complex(0.0f, 0.0f));
    auto rfIndex = [=](int d, int vr, int r) {
        return ((d * kVirtualRx + vr) * kRangeBins + r);
    };

    // Range FFT for each pulse and virtual channel.
    for (int d = 0; d < kDoppler; ++d) {
        for (int vr = 0; vr < kVirtualRx; ++vr) {
            const int chirpIdx = d * kVirtualRx + vr;
            std::vector<float> realIn(kRangeSamples, 0.0f);
            for (int s = 0; s < kRangeSamples; ++s) {
                const int idx = chirpIdx * frame.sampleCount + s;
                if (idx >= frame.realSamples.size()) {
                    continue;
                }
                realIn[s] = frame.realSamples[idx] * rangeWin[s];
            }
            const std::vector<Complex> analytic = hilbertAnalytic(realIn);
            const std::vector<Complex> fft = fftwForward(analytic, kRangeFft);
            for (int r = 0; r < kRangeBins; ++r) {
                rangeFft[rfIndex(d, vr, r)] = fft[r];
            }
        }
    }

    // Remove slow-time mean per [virtualRx, rangeBin].
    for (int vr = 0; vr < kVirtualRx; ++vr) {
        for (int r = 0; r < kRangeBins; ++r) {
            Complex mean(0.0f, 0.0f);
            for (int d = 0; d < kDoppler; ++d) {
                mean += rangeFft[rfIndex(d, vr, r)];
            }
            mean /= static_cast<float>(kDoppler);
            for (int d = 0; d < kDoppler; ++d) {
                rangeFft[rfIndex(d, vr, r)] = (rangeFft[rfIndex(d, vr, r)] - mean) * dopplerWin[d];
            }
        }
    }

    // Doppler FFT along pulse axis and fftshift.
    std::vector<float> rdMap(kDoppler * kRangeBins, 0.0f);
    auto rdIndex = [=](int d, int r) { return d * kRangeBins + r; };
    auto dcIndex = [=](int d, int vr, int r) { return ((d * kVirtualRx + vr) * kRangeBins + r); };
    std::vector<Complex> dopplerCube(kDoppler * kVirtualRx * kRangeBins, Complex(0.0f, 0.0f));
    float maxVal = 1e-12f;
    std::vector<Complex> dopplerIn(kDoppler, Complex(0.0f, 0.0f));
    for (int vr = 0; vr < kVirtualRx; ++vr) {
        for (int r = 0; r < kRangeBins; ++r) {
            for (int d = 0; d < kDoppler; ++d) {
                dopplerIn[d] = rangeFft[rfIndex(d, vr, r)];
            }
            const std::vector<Complex> dopplerOut = fftwForward(dopplerIn, kDoppler);
            for (int d = 0; d < kDoppler; ++d) {
                const int shiftD = (d + kDoppler / 2) % kDoppler;
                dopplerCube[dcIndex(shiftD, vr, r)] = dopplerOut[d];
                const float p = std::norm(dopplerOut[d]);
                rdMap[rdIndex(shiftD, r)] += p;
                maxVal = std::max(maxVal, rdMap[rdIndex(shiftD, r)]);
            }
        }
    }

    if (!std::isfinite(maxVal) || maxVal <= 0.0f) {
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
    std::vector<float> rdNorm(kDoppler * kRangeBins, 0.0f);
    for (int d = 0; d < kDoppler; ++d) {
        for (int r = 0; r < kRangeBins; ++r) {
            rdNorm[rdIndex(d, r)] = std::clamp(rdMap[rdIndex(d, r)] / maxVal, 0.0f, 1.0f);
        }
    }

    const std::vector<uint8_t> detect = fastCfar2D(rdNorm, kDoppler, kRangeBins);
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
    const std::vector<float> &rdNorm,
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
            const float rf = std::clamp(std::min(four - 1.5f, -four + 4.5f), 0.0f, 1.0f);
            const float gf = std::clamp(std::min(four - 0.5f, -four + 3.5f), 0.0f, 1.0f);
            const float bf = std::clamp(std::min(four + 0.5f, -four + 2.5f), 0.0f, 1.0f);
            if (detect[rdIndex(d, r)] != 0) {
                img.setPixel(r, d, qRgb(255, 30, 30));
            } else {
                img.setPixel(r, d, qRgb(static_cast<int>(255.0f * rf),
                                        static_cast<int>(255.0f * gf),
                                        static_cast<int>(255.0f * bf)));
            }
        }
    }
    return img;
}
void ProcessingWorker::init_steering()
{
    static const std::array<std::array<float, 2>, 8> rxBase = {{
        {{0, 0}}, {{-1, 0}}, {{0, 1}}, {{-1, 1}},
        {{2, -2}}, {{1, -2}}, {{2, -1}}, {{1, -1}}
    }};
    static const std::array<std::array<float, 2>, 3> txBase = {{
        {{0, 0}}, {{0, -2}}, {{2, 0}}
    }};
    static const std::array<std::array<float, 2>, 24> virtualPos = [] {
        std::array<std::array<float, 2>, 24> vp{};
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
    constexpr float dim = 0.5f;
    constexpr int searchAngle = 70;
    constexpr int angleStep = 4; // coarser search for real-time speed
    constexpr int gridN = (searchAngle * 2 / angleStep) + 1;
    static const std::vector<Complex> steering = [] {
        std::vector<Complex> sv(gridN * gridN * 24, Complex(0.0f, 0.0f));
        auto sIdx = [](int i, int j, int n) { return ((i * gridN + j) * 24 + n); };
        for (int i = 0; i < gridN; ++i) {
            const float theta = (-searchAngle + i * angleStep) * static_cast<float>(M_PI) / 180.0f;
            for (int j = 0; j < gridN; ++j) {
                const float phi = (-searchAngle + j * angleStep) * static_cast<float>(M_PI) / 180.0f;
                for (int n = 0; n < 24; ++n) {
                    const float phase = virtualPos[n][0] * std::sin(theta) * std::cos(phi) + virtualPos[n][1] * std::sin(phi);
                    const float a = -2.0f * static_cast<float>(M_PI) * dim * phase;
                    sv[sIdx(i, j, n)] = Complex(std::cos(a), std::sin(a));
                }
            }
        }
        return sv;
    }();
    this->steering = steering;

    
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
    constexpr int angleStep = 4; // coarser search for real-time speed
    constexpr int gridN = (searchAngle * 2 / angleStep) + 1;

    constexpr float rRes = 0.08f;
    constexpr float vRes = 0.1f;
    constexpr float maxRange = 128*rRes;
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

                float bestPower = -1.0f;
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

                const float rr = r * rRes;
                const float v = (d - 64.0f) * vRes;
                const float azi = (-searchAngle + bestI * angleStep) * static_cast<float>(M_PI) / 180.0f;
                const float ele = (-searchAngle + bestJ * angleStep) * static_cast<float>(M_PI) / 180.0f;
                const float x = rr * std::sin(azi);
                const float y = rr * std::sin(ele) * std::cos(azi);
                const float z = rr * std::cos(ele) * std::cos(azi);
                const float nx = std::clamp(x / maxRange, -1.0f, 1.0f);
                const float ny = std::clamp(y / maxRange, -1.0f, 1.0f);
                const int px = 320 + static_cast<int>(nx * 270.0f);
                const int py = 320 - static_cast<int>(ny * 270.0f);
                const int speedColor = static_cast<int>(std::clamp((v + 64.0f) / 128.0f, 0.0f, 1.0f) * 255.0f);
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
