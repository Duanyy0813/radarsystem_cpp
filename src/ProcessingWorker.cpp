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

const std::vector<double> &cachedHann(int n)
{
    // Per-thread cache: ProcessingWorker runs in its own thread (there can be
    // several), so a shared mutable cache would need locking on first insert.
    static thread_local std::unordered_map<int, std::vector<double>> cache;
    auto it = cache.find(n);
    if (it == cache.end()) {
        it = cache.emplace(n, hanningWindow(n)).first;
    }
    return it->second;
}

// Fixed radar geometry: every complete frame is exactly 128 doppler loops x
// 24 virtual antennas = 3072 chirps, 128 samples per chirp. The frame length
// is a hardware constant (RadarProtocol::kChirpsPerFrame) and is NOT learned
// from the data, so the DSP geometry is fixed as well.
// chirps_data.reshape(dopplerBins, virtualRx, rangeSamples):
//   * virtualRx   = 24   (fixed 3 TX x 8 RX hardware array);
//   * dopplerBins = 128   (fixed, = kChirpsPerFrame / virtualRx);
//   * rangeSamples = sampleCount (decoded from the chirp packet header);
//   * rangeFft    = 2*rangeSamples (Python fft(..., n=256) zero padding),
//     rangeBins   = rangeSamples   (positive-frequency half).
// For the standard 3072x128 frame this yields 128/24/128/256/128.
struct FrameGeometry
{
    int dopplerBins = RadarProtocol::kDopplerLoops;
    int virtualRx = RadarProtocol::kVirtualRx;
    int rangeSamples = 128;
    int rangeFft = 256;
    int rangeBins = 128;
    bool valid = false;
};

FrameGeometry geometryFor(const RadarFrame &frame)
{
    FrameGeometry geo;
    geo.virtualRx = RadarProtocol::kVirtualRx;
    geo.dopplerBins = RadarProtocol::kDopplerLoops;
    // The parser only emits frames with exactly kChirpsPerFrame chirps; a
    // frame that violates the fixed geometry cannot be reshaped and is
    // rejected here as a final safety net.
    if (frame.chirpCount != RadarProtocol::kChirpsPerFrame || frame.sampleCount <= 0) {
        return geo;
    }
    geo.rangeSamples = frame.sampleCount;
    geo.rangeFft = 2 * geo.rangeSamples;
    geo.rangeBins = geo.rangeSamples;
    // CFAR needs at least a guard+train margin on the doppler axis; a frame
    // shorter than that cannot produce detections but must not crash.
    geo.valid = geo.dopplerBins >= 8 && geo.rangeBins >= 8;
    return geo;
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

// OS-CFAR 虚警概率解析式（指数型杂波、平方律检波）：
//   Pfa(T) = ∏_{i=0}^{k-1} (N - i) / (N - i + T)
// N 为参考单元数，k 为所取顺序统计量的阶次（1 起算），T 为门限系数。
// 该式对 T 严格单调递减，因此可用几何二分反解目标 Pfa 对应的 T，
// 使门限系数只由「虚警率 + 阶次 + 参考单元数」决定，而不依赖经验常数。
double osCfarPfa(int n, int k, double t)
{
    double logPfa = 0.0;
    for (int i = 0; i < k; ++i) {
        logPfa += std::log((static_cast<double>(n) - i) / (static_cast<double>(n) - i + t));
    }
    return std::exp(logPfa);
}

double osCfarThresholdFactor(int n, int k, double pfa)
{
    n = std::max(1, n);
    k = std::clamp(k, 1, n);
    if (!(pfa > 0.0) || pfa >= 1.0) {
        return 1.0;
    }
    double lo = 1e-4;
    double hi = 1e4;
    for (int it = 0; it < 100; ++it) {
        const double mid = std::sqrt(lo * hi);
        if (osCfarPfa(n, k, mid) > pfa) {
            lo = mid; // 门限过低，虚警超过目标
        } else {
            hi = mid;
        }
    }
    return 0.5 * (lo + hi);
}

// CA-CFAR 的闭式门限系数，仅用于与 OS 对比：T = N * (Pfa^(-1/N) - 1)
double caCfarThresholdFactor(int n, double pfa)
{
    n = std::max(1, n);
    if (!(pfa > 0.0) || pfa >= 1.0) {
        return static_cast<double>(n);
    }
    return static_cast<double>(n) * (std::pow(pfa, -1.0 / static_cast<double>(n)) - 1.0);
}

// 二维 CFAR。输入为线性功率图（不是归一化幅度），输出逐单元 0/1 判决。
//
// 与早期简化实现的差别：
//   1. 门限系数由目标 Pfa 解析反解（或配置显式覆盖），不再依赖手调的 alpha；
//   2. 多普勒维按循环处理（fftShift 后该轴是周期的），消除了两侧各 winD 个
//      bin 的盲区；距离维非周期，边界处窗口自然截断；
//   3. 边界 CUT 不再整体跳过，只要有效训练单元数达标（minTrainRatio）就正常
//      判决，并按实际 N、k 重新计算门限系数；
//   4. 支持四子窗"各自取 OS 后取最大"（OSGO）模式，抑制强目标对邻近单元的遮蔽。
std::vector<uint8_t> fastCfar2D(
    const std::vector<double> &power,
    int dopplerBins,
    int rangeBins,
    const ProcessingWorker::FastCfarConfig &config)
{
    using CfarMethod = ProcessingWorker::CfarMethod;
    const size_t total = static_cast<size_t>(std::max(0, dopplerBins)) * std::max(0, rangeBins);
    const int gD = std::max(0, config.guardDoppler);
    const int gR = std::max(0, config.guardRange);
    const int tD = std::max(1, config.trainDoppler);
    const int tR = std::max(1, config.trainRange);
    const int winR = gR + tR;
    if (dopplerBins <= 0 || rangeBins <= 0 || power.size() < total) {
        return std::vector<uint8_t>(total, 0);
    }
    // 多普勒维按循环取值，窗口半宽不得超过半周长，否则同一单元会被重复计入。
    const int winD = std::min(gD + tD, std::max(1, (dopplerBins - 1) / 2));

    const int nominalCells =
        (2 * winD + 1) * (2 * winR + 1) - (2 * gD + 1) * (2 * gR + 1);
    if (nominalCells < 2) {
        return std::vector<uint8_t>(total, 0);
    }
    const int minCells =
        std::max(2, static_cast<int>(std::ceil(config.minTrainRatio * nominalCells)));

    auto idx = [=](int d, int r) { return static_cast<size_t>(d) * rangeBins + r; };
    std::vector<uint8_t> detect(total, 0);

    // 一次扫描内 (N, k) 组合很少（只有距离边界会退化），缓存门限系数避免重复二分。
    std::unordered_map<long long, double> factorCache;
    auto thresholdFactor = [&](int n, int k) -> double {
        if (config.alpha > 0.0) {
            return config.alpha; // 配置显式覆盖，便于与旧结果对齐
        }
        if (config.method == CfarMethod::Ca) {
            return caCfarThresholdFactor(n, config.pfa);
        }
        const long long key = (static_cast<long long>(n) << 32) | static_cast<unsigned>(k);
        auto it = factorCache.find(key);
        if (it != factorCache.end()) {
            return it->second;
        }
        const double factor = osCfarThresholdFactor(n, k, config.pfa);
        factorCache.emplace(key, factor);
        return factor;
    };

    std::vector<double> ring;
    std::vector<double> quad[4];
    ring.reserve(static_cast<size_t>(nominalCells));
    for (auto &q : quad) {
        q.reserve(static_cast<size_t>(nominalCells / 4 + 4));
    }

    // k 为 1 起算的阶次，第 k 小值位于下标 k-1
    auto orderStatistic = [](std::vector<double> &v, int k) {
        std::nth_element(v.begin(), v.begin() + (k - 1), v.end());
        return v[static_cast<size_t>(k - 1)];
    };

    for (int d = 0; d < dopplerBins; ++d) {
        for (int r = 0; r < rangeBins; ++r) {
            const int rrLo = std::max(0, r - winR);
            const int rrHi = std::min(rangeBins - 1, r + winR);
            const bool useQuad = config.perQuadrant && config.method == CfarMethod::Os;
            ring.clear();
            if (useQuad) {
                for (auto &q : quad) {
                    q.clear();
                }
            }

            for (int kd = -winD; kd <= winD; ++kd) {
                // 多普勒维循环：dd 始终落在 [0, dopplerBins)
                const int dd = ((d + kd) % dopplerBins + dopplerBins) % dopplerBins;
                const int base = dd * rangeBins;
                for (int rr = rrLo; rr <= rrHi; ++rr) {
                    if (std::abs(kd) <= gD && std::abs(rr - r) <= gR) {
                        continue; // CUT 与保护单元不参与噪声估计
                    }
                    const double v = power[static_cast<size_t>(base) + rr];
                    ring.push_back(v);
                    if (useQuad) {
                        quad[(kd < 0 ? 0 : 1) * 2 + (rr < r ? 0 : 1)].push_back(v);
                    }
                }
            }

            const int valid = static_cast<int>(ring.size());
            if (valid < minCells) {
                continue; // 训练单元不足，宁可不判也不给不可靠的门限
            }

            const int k = config.rankIndex > 0
                              ? std::clamp(config.rankIndex, 1, valid)
                              : std::clamp(static_cast<int>(std::lround(config.rankRatio * valid)),
                                           1,
                                           valid);

            double noise = 0.0;
            if (config.method == CfarMethod::Ca) {
                double sum = 0.0;
                for (double v : ring) {
                    sum += v;
                }
                noise = sum / static_cast<double>(valid);
            } else if (useQuad) {
                int used = 0;
                for (auto &q : quad) {
                    const int qn = static_cast<int>(q.size());
                    if (qn < 2) {
                        continue;
                    }
                    const int qk =
                        std::clamp(static_cast<int>(std::lround(config.rankRatio * qn)), 1, qn);
                    noise = std::max(noise, orderStatistic(q, qk));
                    ++used;
                }
                if (used == 0) {
                    continue;
                }
            } else {
                noise = orderStatistic(ring, k);
            }

            if (power[idx(d, r)] > thresholdFactor(valid, k) * noise) {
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
    // Same fixed geometry for every frame (128 doppler loops x 24 virtual
    // antennas); recomputing is cheap and keeps the downstream CFAR /
    // beamformer in sync with the parser's constant frame length.
    const FrameGeometry geo = geometryFor(frame);
    PointCloudFrame pointCloud;
    pointCloud.sequence = nextSequence.fetch_add(1, std::memory_order_relaxed);
    pointCloud.timestamp = frame.timestamp;
    pointCloud.chirpCount = frame.chirpCount;
    pointCloud.sampleCount = frame.sampleCount;
    std::vector<uint8_t> selectedDetect;
    const QImage xy = buildXYCloudImage(detect, dopplerCube, geo.dopplerBins,
                                        geo.rangeBins, geo.virtualRx,
                                        &pointCloud, &selectedDetect);
    QImage rd = rawRd;
    if (rdNorm.size() == detect.size() && selectedDetect.size() == detect.size()) {
        rd = renderRdImage(rdNorm, selectedDetect, geo.dopplerBins, geo.rangeBins);
    }
    emit pointCloudReady(pointCloud);
    // 时间戳 = 雷达帧完整到达串口时的墙钟时刻（RadarParser 打的戳），
    // UI 用它在摄像头缓冲里找同一时刻的画面，抵消解析+DSP 的管线延迟
    emit frameProcessed(pointCloud.points.size(), rd, xy,
                        pointCloud.timestamp.toMSecsSinceEpoch());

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
    const FrameGeometry geo = geometryFor(frame);
    if (!geo.valid) {
        QImage debugImg(640, 320, QImage::Format_RGB32);
        debugImg.fill(qRgb(30, 10, 10));
        QPainter p(&debugImg);
        p.setPen(Qt::white);
        p.drawText(20, 40, QStringLiteral("Invalid frame geometry (fixed 128x24=3072 expected)"));
        p.drawText(20, 70, QStringLiteral("chirpCount=%1 sampleCount=%2").arg(frame.chirpCount).arg(frame.sampleCount));
        p.drawText(20, 100, QStringLiteral("dopplerBins=%1 rangeBins=%2 virtualRx=%3")
                                .arg(geo.dopplerBins).arg(geo.rangeBins).arg(geo.virtualRx));
        p.drawText(20, 130, QStringLiteral("chirpCount 必须恰好等于固定值 %1")
                                .arg(RadarProtocol::kChirpsPerFrame));
        p.end();
        static int invalidLogCounter = 0;
        ++invalidLogCounter;
        if ((invalidLogCounter % 100) == 1) {
            qWarning().noquote() << QStringLiteral("[RangeProfile] invalid frame: chirpCount=%1 sampleCount=%2 (log throttled)")
                                        .arg(frame.chirpCount)
                                        .arg(frame.sampleCount);
        }
        if (outRdNorm) {
            outRdNorm->clear();
        }
        return debugImg;
    }

    const int kDoppler = geo.dopplerBins;
    const int kVirtualRx = geo.virtualRx;
    const int kRangeSamples = geo.rangeSamples;
    const int kRangeFft = geo.rangeFft;
    const int kRangeBins = geo.rangeBins;

    // Python-equivalent pipeline:
    // chirps_data.reshape(dopplerBins, virtualRx, rangeSamples)
    // * range_win
    // rangeFFT = fft(..., n=2*rangeSamples, axis=-1)[:,:,:rangeSamples]
    // rangeFFT -= mean(rangeFFT, axis=0, keepdims=True)
    // * doppler_win
    // dopplerFFT = fftshift(fft(rangeFFT, axis=0, n=dopplerBins), axes=0)
    // RDmap = sum(abs(dopplerFFT)^2, axis=1)
    // RDmap /= max(RDmap)
    // Geometry is derived from the actual frame (see geometryFor()), so both
    // the FFT sizes and the windows follow the loaded commond/*.txt.
    const std::vector<double> &rangeWin = cachedHann(kRangeSamples);
    const std::vector<double> &dopplerWin = cachedHann(kDoppler);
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

    // CFAR 直接作用在线性功率图上：门限系数由 Pfa 反解，与量纲无关，
    // 若先按全局最大值归一化，强目标会压低整幅图的判决裕量。
    const std::vector<uint8_t> detect = fastCfar2D(rdMap, kDoppler, kRangeBins, fastCfarConfig_);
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
    config.rankRatio = std::clamp(
        root.value(QStringLiteral("rank_ratio")).toDouble(config.rankRatio), 0.1, 1.0);
    config.alpha = std::max(0.0, root.value(QStringLiteral("alpha")).toDouble(config.alpha));
    config.pfa = root.value(QStringLiteral("pfa")).toDouble(config.pfa);
    if (!(config.pfa > 0.0) || config.pfa >= 1.0) {
        qWarning().noquote() << QStringLiteral("[CFAR] pfa=%1 out of range, fall back to 1e-4").arg(config.pfa);
        config.pfa = 1e-4;
    }
    config.minTrainRatio = std::clamp(
        root.value(QStringLiteral("min_train_ratio")).toDouble(config.minTrainRatio), 0.0, 1.0);
    config.perQuadrant = root.value(QStringLiteral("per_quadrant")).toBool(config.perQuadrant);

    const QString method = root.value(QStringLiteral("method")).toString(QStringLiteral("os")).trimmed().toLower();
    if (method == QStringLiteral("ca") || method == QStringLiteral("ca-cfar")) {
        config.method = ProcessingWorker::CfarMethod::Ca;
    } else {
        config.method = ProcessingWorker::CfarMethod::Os;
        if (method != QStringLiteral("os") && method != QStringLiteral("os-cfar")) {
            qWarning().noquote()
                << QStringLiteral("[CFAR] unknown method '%1', using OS-CFAR").arg(method);
        }
    }

    const int nominalCells = (2 * (config.guardDoppler + config.trainDoppler) + 1)
                                 * (2 * (config.guardRange + config.trainRange) + 1)
                             - (2 * config.guardDoppler + 1) * (2 * config.guardRange + 1);
    const int nominalRank = config.rankIndex > 0
                                ? std::clamp(config.rankIndex, 1, std::max(1, nominalCells))
                                : std::clamp(static_cast<int>(std::lround(config.rankRatio * nominalCells)),
                                             1,
                                             std::max(1, nominalCells));
    const double effectiveFactor =
        config.alpha > 0.0
            ? config.alpha
            : (config.method == ProcessingWorker::CfarMethod::Ca
                   ? caCfarThresholdFactor(nominalCells, config.pfa)
                   : osCfarThresholdFactor(nominalCells, nominalRank, config.pfa));

    qInfo().noquote()
        << QStringLiteral("[CFAR] loaded %1 method=%2 guard=(%3,%4) train=(%5,%6) N=%7 k=%8 "
                          "pfa=%9 alpha=%10(min_train_ratio=%11, per_quadrant=%12)")
               .arg(configPath)
               .arg(config.method == ProcessingWorker::CfarMethod::Ca ? QStringLiteral("CA")
                                                                   : QStringLiteral("OS"))
               .arg(config.guardDoppler)
               .arg(config.guardRange)
               .arg(config.trainDoppler)
               .arg(config.trainRange)
               .arg(nominalCells)
               .arg(nominalRank)
               .arg(config.pfa, 0, 'e', 2)
               .arg(effectiveFactor, 0, 'f', 3)
               .arg(config.minTrainRatio)
               .arg(config.perQuadrant ? QStringLiteral("true") : QStringLiteral("false"));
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
    // Range axis length follows the frame: a 10fps commond that changes the
    // sample count must move the outer ring accordingly, not stay at 128 bins.
    const double maxRange = rangeBins * rRes;
    const double dopplerCenter = dopplerBins * 0.5;
    const double maxSpeed = std::max(1e-6, dopplerCenter * vRes);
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
                const double v = (d - dopplerCenter) * vRes;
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
                const int speedColor = static_cast<int>(
                    std::clamp((v + maxSpeed) / (2.0 * maxSpeed), 0.0, 1.0) * 255.0);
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
