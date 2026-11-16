#include "Iwr6843RdWorker.h"

#include <QMutexLocker>
#include <QFile>
#include <QtEndian>

#include <algorithm>
#include <cmath>

namespace
{
// 从 8 字节一组（I0 I1 Q0 Q1）里取第 s 个复采样点
inline void readComplex(const char *frame, qint64 sampleIndex, float *re, float *im)
{
    const qint64 groupByte = (sampleIndex >> 1) * 8;
    const int lane = int(sampleIndex & 1) * 2;
    const uchar *p = reinterpret_cast<const uchar *>(frame + groupByte);
    *re = float(qint16(qFromLittleEndian<quint16>(p + lane)));
    *im = float(qint16(qFromLittleEndian<quint16>(p + 4 + lane)));
}

// 与华为 RdWorker 完全相同的 jet 色图：v = 线性功率 / 本帧最大功率。
// 两张谱图放一起时颜色含义相同 —— 红就是这一帧相对最强的回波。
inline QRgb jet(float v)
{
    const float four = 4.0f * v;
    const int r = static_cast<int>(255.0f * std::clamp(std::min(four - 1.5f, -four + 4.5f), 0.0f, 1.0f));
    const int g = static_cast<int>(255.0f * std::clamp(std::min(four - 0.5f, -four + 3.5f), 0.0f, 1.0f));
    const int b = static_cast<int>(255.0f * std::clamp(std::min(four + 0.5f, -four + 2.5f), 0.0f, 1.0f));
    return qRgb(r, g, b);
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
    rangeFft_.reset(params_.numAdcSamples);
    // 距离维保持 128 点 FFT（不补零）；速度维补零到 2×loops（64→128），
    // 只加密频率采样，零速位置与最大不模糊速度都不变。
    dopplerFft_.reset(params_.rdVelocityBins());
    // Hann：快时间 N 点、慢时间 loops 点（补零部分不参与加窗）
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
    {
        QMutexLocker lock(const_cast<QMutex *>(&mutex_));
        p = params_;
        hf = hannFast_;
        hs = hannSlow_;
    }
    if (!rangeFft_.valid() || !dopplerFft_.valid()) {
        return QImage();
    }
    const int n = p.numAdcSamples;
    const int loops = p.numLoops;
    const int dbins = p.rdVelocityBins(); // 速度维 FFT 点数（补零到 2×loops）
    const int rx = p.numRx;
    const int tx = p.numTx;
    const int chirps = p.chirpsPerFrame();
    if (frame.size() < p.frameBytes()) {
        return QImage();
    }

    // ---- 1/2. 快时间：Hann → N 点 rangeFFT ----
    //
    // Q 取反必须做在**输入样本**上（x = I - jQ），不是在 FFT 输出上：对频谱的
    // 虚部取反只是把相位共轭，幅度谱一点不变（距离维不会镜像），却把慢时间的
    // 相位走向翻了过来 —— 结果就是距离不镜像、多普勒镜像，两个维度的符号约定
    // 打架。交接文档 4.3 说的是硬件 ADC 的 Q 与上位机约定相反，所以要在样本上修。
    //
    // 这一步只加窗和 FFT：不去直流、不减去均值。静止目标本来就该停在零速，
    // 减去快时间均值只会把近距的强反射摊到整个距离谱上。
    std::vector<std::complex<float>> cube(size_t(chirps) * rx * n);
    std::vector<std::complex<float>> buf(static_cast<size_t>(std::max(n, dbins)));
    for (int c = 0; c < chirps; ++c) {
        for (int r = 0; r < rx; ++r) {
            const qint64 base = qint64(c * rx + r) * n;
            for (int k = 0; k < n; ++k) {
                float re = 0.0f;
                float im = 0.0f;
                readComplex(frame.constData(), base + k, &re, &im);
                buf[size_t(k)] = std::complex<float>(re, -im) * hf[size_t(k)];
            }
            rangeFft_.forward(buf.data());
            std::complex<float> *dst = cube.data() + size_t(base);
            for (int k = 0; k < n; ++k) {
                dst[k] = buf[size_t(k)];
            }
        }
    }

    // ---- 3/4/5/6. 慢时间：均值 MTI → Hann → 补零 → dopplerFFT → fftshift → 非相干累加 ----
    //
    // TDM MIMO 下 TX 轮流发，每个 TX 各自是一条慢时间序列（chirp 序 c = k*tx+t），
    // 所以按 TX 分别做多普勒 FFT，再把 numTx×numRx 个虚拟通道的功率直接相加。
    //
    // MTI 放在**加窗之前**：先把原始慢时间序列的复均值减掉，再乘 Hann 窗做 FFT。
    // 减掉的是信号本身的直流（静止目标+静止杂波的恒定相位分量），加窗只是对
    // 剩下的起伏量做变迹，不会把"窗函数的直流"混进来 —— 顺序反过来的话，
    // 减掉的是加窗后序列的加权均值，会多留一层窗引起的肩部。
    //
    // 补零只在 FFT 输入缓冲的后半段写 0：Hann 与均值都只用真实的 loops 个样本。
    // FFT 点数翻倍只是把频率采样加密一倍，零速从第 loops/2 行移到第 loops 行，
    // 最大不模糊速度不变（观测时长没变）。
    //
    // fftshift 在写回时就做掉：第 k 个 FFT bin 落到 (k + dbins/2) % dbins 行，
    // 零速正好在中间行。不做 shift 的话零速在第 0 行，卷到图的上下两侧，
    // 看起来就像"总有一个速度不为 0 的亮点"。
    std::vector<double> power(size_t(n) * size_t(dbins), 0.0);
    for (int t = 0; t < tx; ++t) {
        for (int r = 0; r < rx; ++r) {
            for (int rb = 0; rb < n; ++rb) {
                std::complex<float> mean(0.0f, 0.0f);
                for (int k = 0; k < loops; ++k) {
                    const int c = k * tx + t;
                    const std::complex<float> v = cube[size_t((qint64(c) * rx + r) * n + rb)];
                    buf[size_t(k)] = v;
                    mean += v;
                }
                mean /= float(loops);
                for (int k = 0; k < loops; ++k) {
                    buf[size_t(k)] = (buf[size_t(k)] - mean) * hs[size_t(k)];
                }
                // 上一轮 FFT 写过 buf，补零段必须每帧显式清掉
                for (int k = loops; k < dbins; ++k) {
                    buf[size_t(k)] = std::complex<float>(0.0f, 0.0f);
                }
                dopplerFft_.forward(buf.data());
                double *dst = power.data() + size_t(rb) * size_t(dbins);
                for (int k = 0; k < dbins; ++k) {
                    const int row = (k + dbins / 2) % dbins;
                    dst[row] += double(std::norm(buf[size_t(k)]));
                }
            }
        }
    }

    // ---- 显示：线性功率 / 本帧最大值，与华为 RD 谱同一套配色 ----
    // dB 相对中值只用来判「峰值够不够算目标」和状态栏读数，不参与配色。
    // 两张谱图放一起时红色都代表那一帧相对最强的回波，语义一致。
    const double maxVal = std::max(1e-12, *std::max_element(power.begin(), power.end()));
    std::vector<double> samples(power);
    std::nth_element(samples.begin(), samples.begin() + samples.size() / 2, samples.end());
    const double noise = std::max(samples.at(samples.size() / 2), 1e-12);

    QImage img(n, dbins, QImage::Format_RGB32);
    img.fill(Qt::black);
    double bestDb = -1e9;
    int bestX = -1;
    int bestY = -1;
    for (int rb = 0; rb < n; ++rb) {
        const double *row = power.data() + size_t(rb) * size_t(dbins);
        for (int k = 0; k < dbins; ++k) {
            const float v = static_cast<float>(std::clamp(row[k] / maxVal, 0.0, 1.0));
            img.setPixel(rb, k, jet(v));
            const double db = 10.0 * std::log10(std::max(row[k], 1e-12) / noise);
            if (db > bestDb) {
                bestDb = db;
                bestX = rb;
                bestY = k;
            }
        }
    }
    const bool det = bestX >= 0 && bestDb >= kDetectSnrDb;

    // IWR_RD_RAW=<路径>：把本帧的 dB 矩阵按 float32 原样落一份，供
    // tools/rd_reference.py 逐格比对（PNG 是有损的伪彩，验不了算法）。
    // 只写第一帧，避免每帧覆盖同一个文件。
    static std::atomic<bool> rawDumped{false};
    if (!rawDumped.load(std::memory_order_relaxed)) {
        const QByteArray rawPath = qgetenv("IWR_RD_RAW");
        if (!rawPath.isEmpty()) {
            QFile f(QString::fromLocal8Bit(rawPath));
            if (f.open(QIODevice::WriteOnly)) {
                qint32 head[2] = {n, dbins};
                f.write(reinterpret_cast<const char *>(head), sizeof(head));
                std::vector<float> db(size_t(n) * size_t(dbins));
                for (int rb = 0; rb < n; ++rb) {
                    const double *row = power.data() + size_t(rb) * size_t(dbins);
                    for (int k = 0; k < dbins; ++k) {
                        db[size_t(rb) * size_t(dbins) + size_t(k)] =
                            float(10.0 * std::log10(std::max(row[k], 1e-12) / noise));
                    }
                }
                f.write(reinterpret_cast<const char *>(db.data()),
                        qint64(db.size()) * qint64(sizeof(float)));
                f.close();
                rawDumped.store(true, std::memory_order_relaxed);
            }
        }
    }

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
