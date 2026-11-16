#include "Iwr6843RdWorker.h"

#include <QMutexLocker>
#include <QFile>
#include <QtEndian>

#include <algorithm>
#include <cmath>

namespace
{
// 配色标尺：以本帧噪声中值为 0 dB，天花板 60 dB。
//
// 以前写 20 dB 是为了把 MTI 之后的残差挤到可见范围；现在链路里没有 MTI，
// 强静止反射（0 距离附近的收发泄漏、2.25 m 处那个 56 dB 的回波）是真实读数，
// 动态范围本来就有 60 dB 以上，20 dB 的天花板会让半个画面饱和成红色。
constexpr double kDisplayMaxDb = 60.0;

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
    rangeFft_.reset(params_.numAdcSamples);
    dopplerFft_.reset(params_.numLoops);
    // Hann：快时间 N 点、慢时间 loops 点，各自在自己的维度上用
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
    std::vector<std::complex<float>> buf(static_cast<size_t>(std::max(n, loops)));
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

    // ---- 3/4/5/6. 慢时间：Hann → 均值 MTI → loops 点 dopplerFFT → fftshift → 非相干累加 ----
    //
    // TDM MIMO 下 TX 轮流发，每个 TX 各自是一条慢时间序列（chirp 序 c = k*tx+t），
    // 所以按 TX 分别做多普勒 FFT，再把 numTx×numRx 个虚拟通道的功率直接相加。
    //
    // MTI 放在**加窗之后、FFT 之前**：脉冲维减复均值，频域上就是把零速 bin 置零，
    // 静止目标和静止杂波被抑制，只留运动目标。位置是有讲究的 ——
    // 先加窗再减均值，减掉的是"加窗后序列"的直流分量；先减均值再加窗减掉的是
    // 原始序列的直流，两者差一个窗内加权，残留形状不一样。这里按交接约定的
    // 顺序：加窗 → 减均值 → FFT。
    //
    // fftshift 在写回时就做掉：第 k 个 FFT bin 落到 (k + loops/2) % loops 行，
    // 零速正好在中间行（loops/2）。不做 shift 的话零速在第 0 行，卷到图的上下
    // 两侧，看起来就像"总有一个速度不为 0 的亮点"。
    std::vector<double> power(size_t(n) * size_t(loops), 0.0);
    for (int t = 0; t < tx; ++t) {
        for (int r = 0; r < rx; ++r) {
            for (int rb = 0; rb < n; ++rb) {
                std::complex<float> mean(0.0f, 0.0f);
                for (int k = 0; k < loops; ++k) {
                    const int c = k * tx + t;
                    const std::complex<float> v =
                        cube[size_t((qint64(c) * rx + r) * n + rb)] * hs[size_t(k)];
                    buf[size_t(k)] = v;
                    mean += v;
                }
                mean /= float(loops);
                for (int k = 0; k < loops; ++k) {
                    buf[size_t(k)] -= mean;
                }
                dopplerFft_.forward(buf.data());
                double *dst = power.data() + size_t(rb) * size_t(loops);
                for (int k = 0; k < loops; ++k) {
                    const int row = (k + loops / 2) % loops;
                    dst[row] += double(std::norm(buf[size_t(k)]));
                }
            }
        }
    }

    // ---- 显示 ----
    // 这里只做配色，不碰数据：0 dB = 本帧所有单元的中值（噪声底），
    // 上限 kDisplayMaxDb。中值只用来定颜色标尺和「算不算检出」的门槛，
    // 不参与上面的 FFT 链路，也不改变任何一格的功率值。
    std::vector<double> samples(power);
    std::nth_element(samples.begin(), samples.begin() + samples.size() / 2, samples.end());
    const double noise = std::max(samples.at(samples.size() / 2), 1e-12);

    QImage img(n, loops, QImage::Format_RGB32);
    img.fill(Qt::black);
    double bestDb = -1e9;
    int bestX = -1;
    int bestY = -1;
    for (int rb = 0; rb < n; ++rb) {
        const double *row = power.data() + size_t(rb) * size_t(loops);
        for (int k = 0; k < loops; ++k) {
            const double db = 10.0 * std::log10(std::max(row[k], 1e-12) / noise);
            img.setPixel(rb, k, jet(std::clamp(db / kDisplayMaxDb, 0.0, 1.0)));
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
                qint32 head[2] = {n, loops};
                f.write(reinterpret_cast<const char *>(head), sizeof(head));
                std::vector<float> db(size_t(n) * size_t(loops));
                for (int rb = 0; rb < n; ++rb) {
                    const double *row = power.data() + size_t(rb) * size_t(loops);
                    for (int k = 0; k < loops; ++k) {
                        db[size_t(rb) * size_t(loops) + size_t(k)] =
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
