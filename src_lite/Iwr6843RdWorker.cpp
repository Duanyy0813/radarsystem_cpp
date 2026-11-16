#include "Iwr6843RdWorker.h"

#include <QMutexLocker>
#include <QtEndian>

#include <algorithm>
#include <cmath>

namespace
{
constexpr int kGuardBins = 6;   // 距离两端各 6 个单元置黑（隐藏近距泄漏与边界）
constexpr double kDisplayMaxDb = 20.0;

// 从 8 字节一组（I0 I1 Q0 Q1）里取第 s 个复采样点
inline void readComplex(const char *frame, qint64 sampleIndex, float *re, float *im)
{
    const qint64 groupByte = (sampleIndex >> 1) * 8;
    const int lane = int(sampleIndex & 1) * 2;
    const uchar *p = reinterpret_cast<const uchar *>(frame + groupByte);
    *re = float(qint16(qFromLittleEndian<quint16>(p + lane)));
    *im = float(qint16(qFromLittleEndian<quint16>(p + 4 + lane)));
}

// 标准 jet 伪彩（v 已归一到 0…1）。与华为版 RdWorker 的配色一致，
// 两张谱图放一起时颜色含义相同。
QRgb jet(double v)
{
    v = std::clamp(v, 0.0, 1.0);
    const double four = 4.0 * v;
    int r = 0;
    int g = 0;
    int b = 0;
    if (four < 1.0) {
        b = int(255 * (0.5 + 0.5 * four));
        g = 0;
        r = 0;
    } else if (four < 2.0) {
        b = 255;
        g = int(255 * (four - 1.0));
        r = 0;
    } else if (four < 3.0) {
        b = int(255 * (3.0 - four));
        g = 255;
        r = int(255 * (four - 2.0));
    } else {
        b = 0;
        g = int(255 * (4.0 - four));
        r = 255;
    }
    return qRgb(std::clamp(r, 0, 255), std::clamp(g, 0, 255), std::clamp(b, 0, 255));
}
} // namespace

Iwr6843RdWorker::Iwr6843RdWorker(QObject *parent)
    : QObject(parent)
{
}

void Iwr6843RdWorker::setParams(const Iwr6843Params &params)
{
    QMutexLocker lock(&mutex_);
    params_ = params;
    dopplerBins_ = 128;
    rangeFft_.reset(params_.numAdcSamples);
    dopplerFft_.reset(params_.numLoops);
    hannFast_.resize(size_t(params_.numAdcSamples));
    for (int i = 0; i < params_.numAdcSamples; ++i) {
        hannFast_[size_t(i)] = float(0.5 - 0.5 * std::cos(2.0 * M_PI * i / params_.numAdcSamples));
    }
    hannSlow_.resize(size_t(params_.numLoops));
    for (int i = 0; i < params_.numLoops; ++i) {
        hannSlow_[size_t(i)] = float(0.5 - 0.5 * std::cos(2.0 * M_PI * i / params_.numLoops));
    }
    queue_.clear();
}

void Iwr6843RdWorker::setMtiEnabled(bool on)
{
    mtiEnabled_.store(on, std::memory_order_relaxed);
    {
        QMutexLocker lock(&mutex_);
        queue_.clear();   // 换算法了，压着的旧帧没意义
    }
}

void Iwr6843RdWorker::enqueueFrame(const QByteArray &frame, qint64 tsMs, bool gapFilled)
{
    if (gapFilled) {
        // 补过零的帧不能出图：实测在一个 chirp 中间补 1 个包（1456 B）的零，
        // 慢时间就被污染成几条竖直亮线，>10 dB 的单元从 0.07% 涨到 3.6%，
        // 看上去就是整幅谱「跳」了一下。真机正常采集是 0 丢包，所以代价很小。
        ++skippedGapFrames_;
        if (gapStreak_ >= kMaxGapSkipStreak) {
            gapStreak_ = 0;   // 连续坏帧太多：放一张过去，别让画面彻底冻住
        } else {
            ++gapStreak_;
            return;
        }
    } else {
        gapStreak_ = 0;
    }
    bool needSchedule = false;
    {
        QMutexLocker lock(&mutex_);
        // 处理跟不上时只留最新一帧：界面可以跳帧，但不能越拖越远
        if (queue_.size() >= 1) {
            queue_.clear();
        }
        queue_.enqueue(qMakePair(frame, tsMs));
        if (!scheduled_) {
            scheduled_ = true;
            needSchedule = true;
        }
    }
    if (needSchedule) {
        QMetaObject::invokeMethod(this, "processPending", Qt::QueuedConnection);
    }
}

void Iwr6843RdWorker::processPending()
{
    for (;;) {
        QPair<QByteArray, qint64> item;
        {
            QMutexLocker lock(&mutex_);
            if (queue_.isEmpty()) {
                scheduled_ = false;
                return;
            }
            // 队列里可能压着两帧（正在算的时候又来了一帧）：只算最新的那一帧。
            // 老的那帧已经过期了，算完再显示只会多一层延迟。
            while (queue_.size() > 1) {
                queue_.dequeue();
            }
            item = queue_.dequeue();
        }
        int px = -1;
        int py = -1;
        double pdb = 0.0;
        bool detected = false;
        const QImage img = buildRd(item.first, &px, &py, &pdb, &detected);
        if (!img.isNull()) {
            emit rdImageReady(img, item.second);
            emit rdPeakReady(px, py, pdb, detected, item.second);
        }
    }
}

QImage Iwr6843RdWorker::buildRd(const QByteArray &frame, int *peakX, int *peakY,
                               double *peakDb, bool *detected)
{
    Iwr6843Params p;
    std::vector<float> hf;
    std::vector<float> hs;
    bool mti = true;
    {
        QMutexLocker lock(const_cast<QMutex *>(&mutex_));
        p = params_;
        hf = hannFast_;
        hs = hannSlow_;
        mti = mtiEnabled_.load(std::memory_order_relaxed);
    }
    if (!rangeFft_.valid() || !dopplerFft_.valid()) {
        return QImage();
    }
    const int n = p.numAdcSamples;
    const int loops = p.numLoops;
    const int rx = p.numRx;
    const int tx = p.numTx;
    const int chirps = p.chirpsPerFrame();
    if (frame.size() < p.frameBytes()) {
        return QImage();
    }

    // ---- 快时间：per (chirp, RX) Q 取反 → 去直流 → Hann → FFT ----
    //
    // Q 取反必须做在**输入样本**上（x = I - jQ），不是在 FFT 输出上：对频谱的
    // 虚部取反只是把相位共轭，幅度谱一点不变（距离维不会镜像），却把慢时间的
    // 相位走向翻了过来 —— 结果就是距离不镜像、多普勒镜像，两个维度的符号约定
    // 打架。交接文档 4.3 说的是硬件 ADC 的 Q 与上位机约定相反，所以要在样本上修。
    std::vector<std::complex<float>> cube(size_t(chirps) * rx * n);
    std::vector<std::complex<float>> buf(static_cast<size_t>(std::max(n, loops)));
    for (int c = 0; c < chirps; ++c) {
        for (int r = 0; r < rx; ++r) {
            const qint64 base = qint64(c * rx + r) * n;
            float meanRe = 0.0f;
            float meanIm = 0.0f;
            for (int k = 0; k < n; ++k) {
                float re = 0.0f;
                float im = 0.0f;
                readComplex(frame.constData(), base + k, &re, &im);
                im = -im;   // 硬件 Q 符号相反
                buf[size_t(k)] = std::complex<float>(re, im);
                meanRe += re;
                meanIm += im;
            }
            meanRe /= n;
            meanIm /= n;
            for (int k = 0; k < n; ++k) {
                std::complex<float> v = buf[size_t(k)] - std::complex<float>(meanRe, meanIm);
                v *= hf[size_t(k)];
                buf[size_t(k)] = v;
            }
            rangeFft_.forward(buf.data());
            std::complex<float> *dst = cube.data() + size_t(base);
            for (int k = 0; k < n; ++k) {
                dst[k] = buf[size_t(k)];
            }
        }
    }

    // ---- 慢时间：per (TX, RX, 距离单元) 复域减均值 → Hann → FFT ----
    std::vector<double> power(size_t(n) * size_t(dopplerBins_), 0.0);
    std::vector<double> slowPow(static_cast<size_t>(loops));
    for (int t = 0; t < tx; ++t) {
        for (int r = 0; r < rx; ++r) {
            for (int rb = 0; rb < n; ++rb) {
                float meanRe = 0.0f;
                float meanIm = 0.0f;
                for (int k = 0; k < loops; ++k) {
                    const int c = k * tx + t;
                    const std::complex<float> v =
                        cube[size_t((qint64(c) * rx + r) * n + rb)];
                    buf[size_t(k)] = v;
                    meanRe += v.real();
                    meanIm += v.imag();
                }
                meanRe /= loops;
                meanIm /= loops;
                for (int k = 0; k < loops; ++k) {
                    std::complex<float> v = buf[size_t(k)] - std::complex<float>(meanRe, meanIm);
                    if (!mti) {
                        v = buf[size_t(k)];   // 关掉 MTI：保留零速，静止目标留在中间行
                    }
                    v *= hs[size_t(k)];
                    buf[size_t(k)] = v;
                }
                dopplerFft_.forward(buf.data());
                for (int k = 0; k < loops; ++k) {
                    slowPow[size_t(k)] = double(std::norm(buf[size_t(k)]));
                }
                // 多普勒维线性插值到 dopplerBins_（功率域插值，只为显示比例）
                double *dst = power.data() + size_t(rb) * size_t(dopplerBins_);
                for (int k = 0; k < dopplerBins_; ++k) {
                    const double src = double(k) * double(loops) / double(dopplerBins_);
                    const int i0 = std::min(int(src), loops - 1);
                    const int i1 = std::min(i0 + 1, loops - 1);
                    const double frac = src - double(i0);
                    dst[k] += slowPow[size_t(i0)] * (1.0 - frac) + slowPow[size_t(i1)] * frac;
                }
            }
        }
    }

    // ---- 归一化 + 伪彩 ----
    // 噪声底取所有非 guard 单元的中值：MTI 之后峰值/噪声通常只有 11~14 dB，
    // 用绝对功率显示会被噪声填满（交接文档 6）
    std::vector<double> samples;
    samples.reserve(power.size());
    for (int rb = kGuardBins; rb < n - kGuardBins; ++rb) {
        const double *row = power.data() + size_t(rb) * size_t(dopplerBins_);
        samples.insert(samples.end(), row, row + dopplerBins_);
    }
    if (samples.empty()) {
        return QImage();
    }
    std::nth_element(samples.begin(), samples.begin() + samples.size() / 2, samples.end());
    const double noise = std::max(samples.at(samples.size() / 2), 1e-12);

    QImage img(n, dopplerBins_, QImage::Format_RGB32);
    img.fill(Qt::black);
    // 上屏就是这一帧的实测 dB，不做时域平滑。
    //
    // 之前这里做过 0.55/0.45 的指数遗忘，那是为了掩盖「补零坏帧」造成的整幅跳变；
    // 现在坏帧在 enqueueFrame 里直接不出图，剩下的逐帧起伏是传感器的真实噪声，
    // 抹平它等于把数据改了：静止目标的功率、缓慢移动目标的多普勒都会被人为压低，
    // 而且读数永远落后真实值半个时间常数。画面要稳就靠把读取做稳（不丢包、
    // 不补零、不排队），不靠滤波。
    double bestDb = -1e9;
    int bestX = -1;
    int bestY = -1;
    for (int rb = 0; rb < n; ++rb) {
        const double *row = power.data() + size_t(rb) * size_t(dopplerBins_);
        for (int k = 0; k < dopplerBins_; ++k) {
            if (rb < kGuardBins || rb >= n - kGuardBins) {
                continue; // 留黑
            }
            const double db = 10.0 * std::log10(std::max(row[k], 1e-12) / noise);
            const double v = std::clamp(db / kDisplayMaxDb, 0.0, 1.0);
            const int y = (k + dopplerBins_ / 2) % dopplerBins_;
            img.setPixel(rb, y, jet(v));
            // 峰值判定与上屏分开：图照画（那是真实读数），但「哪里是目标」要
            // 排除 MTI 的零速泄漏带 —— 否则静止场景下报出来的永远是零速旁边
            // 那一两行残留，看上去就像「总有一个速度不为 0 的目标」。
            //
            // 判据要按**插值前的 64 点 bin** 算：显示行 k 是由 i0/i1 两个 64 点
            // bin 线性插出来的，只要有一个落在泄漏带里，这一行就带着 MTI 残留
            // 的能量（实测按显示行数排除 6 不够，插值点会把 |k64|=3 的能量
            // 原样带出来，静止场景仍报 31 dB）。
            if (mti) {
                const double src = double(k) * double(loops) / double(dopplerBins_);
                const int i0 = std::min(int(src), loops - 1);
                const int i1 = std::min(i0 + 1, loops - 1);
                auto inLeak = [loops](int b) {
                    const int s = (b <= loops / 2) ? b : b - loops;
                    return std::abs(s) <= kZeroLeakBins;
                };
                if (inLeak(i0) || inLeak(i1)) {
                    continue;
                }
            }
            if (db > bestDb) {
                bestDb = db;
                bestX = rb;
                bestY = y;
            }
        }
    }
    const double detThresh = mti ? kDetectSnrDb : kDetectSnrDbMtiOff;
    const bool det = bestX >= 0 && bestDb >= detThresh;
    if (peakX) {
        *peakX = bestX;
    }
    if (peakY) {
        *peakY = bestY;
    }
    if (peakDb) {
        *peakDb = bestDb;
    }
    if (detected) {
        *detected = det;
    }
    return img;
}
