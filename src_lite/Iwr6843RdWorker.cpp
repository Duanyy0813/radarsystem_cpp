#include "Iwr6843RdWorker.h"

#include <QMutexLocker>
#include <QElapsedTimer>
#include <QFile>
#include <QDebug>
#include <QtEndian>

#include <algorithm>
#include <cmath>
#include <cstdlib>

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

// 标定模式的显示口径与华为一致：0 dB = 全图噪声中值，+60 dB 以上饱和，
// 仍用与常规预览相同的 jet 色图。实测（capture_2026-11-19）：关 MTI 时
// 0.15 m 静止泄漏最高（+67 dB），2.55 m 的人约 +38~46 dB、3.3 m 约 +50 dB，
// 背景多数在 0~10 dB。若以本帧最大值为满量程，目标会被泄漏压到 -30 dB
// 附近，jet 上就是深蓝/近黑，几乎看不见。
constexpr double kCalibSnrDb = 60.0;
} // namespace

Iwr6843RdWorker::Iwr6843RdWorker(QObject *parent)
    : QObject(parent)
{
    const QByteArray maxFps = qgetenv("IWR_RD_MAX_FPS");
    if (!maxFps.isEmpty()) {
        bool ok = false;
        const int v = maxFps.toInt(&ok);
        if (ok) {
            forcedMaxDisplayFps_ = std::max(0, v);
        }
    }
}

void Iwr6843RdWorker::setParams(const Iwr6843Params &params)
{
    QMutexLocker lock(&mutex_);
    params_ = params;
    rangeFft_.reset(params_.numAdcSamples);
    // 距离维 N 点 FFT（N = 采样数）、速度维 loops 点 FFT（loops = 脉冲数），
    // 两个维度都不补零：FFT 点数与采样数一致。
    dopplerFft_.reset(params_.rdVelocityBins());
    // Hann：快时间 N 点、慢时间 loops 点
    hannFast_.resize(size_t(params_.numAdcSamples));
    for (int i = 0; i < params_.numAdcSamples; ++i) {
        hannFast_[size_t(i)] = float(0.5 - 0.5 * std::cos(2.0 * M_PI * i / params_.numAdcSamples));
    }
    hannSlow_.resize(size_t(params_.numLoops));
    for (int i = 0; i < params_.numLoops; ++i) {
        hannSlow_[size_t(i)] = float(0.5 - 0.5 * std::cos(2.0 * M_PI * i / params_.numLoops));
    }
    // 按当前波形一次分配好，buildRd() 里只 fill / 覆盖，不再每帧 new 近 1 MB。
    const size_t chirps = size_t(params_.chirpsPerFrame());
    cube_.resize(chirps * size_t(params_.numRx) * size_t(params_.numAdcSamples));
    fftBuf_.resize(size_t(std::max(params_.numAdcSamples, params_.rdVelocityBins())));
    power_.assign(size_t(params_.numAdcSamples) * size_t(params_.rdVelocityBins()), 0.0);
    samples_.resize(power_.size());
    computeMsEwma_ = 0.0;
    lastAcceptedTsMs_ = 0;
    queue_.clear();
}

int Iwr6843RdWorker::throttleIntervalMsLocked() const
{
    // 采集期间预览至少 100 ms 一图：RD 计算只服务屏幕，ti.bin 的每一帧
    // 都由 UDP 收包线程直接进对齐队列，跟这里出多少张图无关。
    const int captureFloor = captureMode_ ? 100 : 0;
    if (forcedMaxDisplayFps_ > 0) {
        return std::max(captureFloor, std::max(1, 1000 / forcedMaxDisplayFps_));
    }
    if (computeMsEwma_ <= 30.0) {
        return captureFloor;   // 17 ms 一帧以内不必限；台机和快笔记本行为不变
    }
    // 让 RD 的 CPU 占用约一半：算 40 ms 就 80 ms 出一图（12.5 fps），
    // 算 100 ms 就压到 5 fps。上限 200 ms 防止极端慢机器画面彻底不动。
    return std::max(captureFloor, int(std::min(200.0, 2.0 * computeMsEwma_)));
}

void Iwr6843RdWorker::setCaptureMode(bool on)
{
    QMutexLocker lock(&mutex_);
    if (captureMode_ == on) {
        return;
    }
    captureMode_ = on;
    // 切换后第一帧立刻出图：否则进入采集后可能还要等满一个间隔
    lastAcceptedTsMs_ = 0;
}

void Iwr6843RdWorker::setMtiEnabled(bool on)
{
    mtiEnabled_.store(on, std::memory_order_relaxed);
}

void Iwr6843RdWorker::setDbScale(bool on)
{
    dbScale_.store(on, std::memory_order_relaxed);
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
        // 只给「显示」限频，收包/落盘仍在 UDP 线程全速进行。Windows 笔记本
        // 上若 RD 单帧算了 40 ms，再按 20 fps 全画就会吃掉两个核、把收包线程
        // 挤掉包；这里按实测耗时自动把上屏压到约半帧率，数据一帧不少。
        const int interval = throttleIntervalMsLocked();
        if (interval > 0 && lastAcceptedTsMs_ > 0 && tsMs > 0
            && tsMs - lastAcceptedTsMs_ < interval) {
            return;
        }
        // 处理跟不上时只留最新一帧：界面可以跳帧，但不能越拖越远
        if (queue_.size() >= 1) {
            queue_.clear();
        }
        queue_.enqueue(qMakePair(frame, tsMs));
        lastAcceptedTsMs_ = tsMs;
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
    QElapsedTimer buildTimer;
    buildTimer.start();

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
    const int dbins = p.rdVelocityBins(); // 速度维 FFT 点数（= loops，不补零）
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
    auto &cube = cube_;
    auto &buf = fftBuf_;
    if (cube.size() != size_t(chirps) * size_t(rx) * size_t(n)
        || buf.size() < size_t(std::max(n, dbins))) {
        return QImage();
    }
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

    // ---- 3/4/5/6. 慢时间：均值 MTI → Hann → loops 点 dopplerFFT → fftshift → 非相干累加 ----
    //
    // TDM MIMO 下 TX 轮流发，每个 TX 各自是一条慢时间序列（chirp 序 c = k*tx+t），
    // 所以按 TX 分别做多普勒 FFT，再把 numTx×numRx 个虚拟通道的功率直接相加。
    //
    // MTI 放在**加窗之前**：先把原始慢时间序列的复均值减掉，再乘 Hann 窗做 FFT。
    // 减掉的是信号本身的直流（静止目标+静止杂波的恒定相位分量），加窗只是对
    // 剩下的起伏量做变迹，不会把"窗函数的直流"混进来 —— 顺序反过来的话，
    // 减掉的是加窗后序列的加权均值，会多留一层窗引起的肩部。
    //
    // 多普勒 FFT 点数与脉冲数一致（loops 点，不补零）：每个 bin 就是真实
    // 速度分辨率对应的间隔，零速在 dbins/2 行。
    //
    // fftshift 在写回时就做掉：第 k 个 FFT bin 落到 (k + dbins/2) % dbins 行，
    // 零速正好在中间行。不做 shift 的话零速在第 0 行，卷到图的上下两侧，
    // 看起来就像"总有一个速度不为 0 的亮点"。
    auto &power = power_;
    std::fill(power.begin(), power.end(), 0.0);
    const bool mti = mtiEnabled_.load(std::memory_order_relaxed);
    for (int t = 0; t < tx; ++t) {
        for (int r = 0; r < rx; ++r) {
            for (int rb = 0; rb < n; ++rb) {
                std::complex<float> mean(0.0f, 0.0f);
                for (int k = 0; k < loops; ++k) {
                    const int c = k * tx + t;
                    const std::complex<float> v = cube[size_t((qint64(c) * rx + r) * n + rb)];
                    buf[size_t(k)] = v;
                    if (mti) {
                        mean += v;
                    }
                }
                if (mti) {
                    mean /= float(loops);
                    for (int k = 0; k < loops; ++k) {
                        buf[size_t(k)] = (buf[size_t(k)] - mean) * hs[size_t(k)];
                    }
                } else {
                    // 标定模式：不去零速，只加慢时间窗
                    for (int k = 0; k < loops; ++k) {
                        buf[size_t(k)] *= hs[size_t(k)];
                    }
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
    auto &samples = samples_;
    samples = power;
    std::nth_element(samples.begin(), samples.begin() + samples.size() / 2, samples.end());
    const double noise = std::max(samples.at(samples.size() / 2), 1e-12);

    // 显示坐标与华为 RD 对齐：横向 x = 距离 bin，纵向 y = 速度行。
    // power 在内存里按 [距离][速度] 排（power[rb*dbins + k]），着色时必须
    // 用速度行 k 选 scanLine(y)、用距离 rb 选行内像素 x。原来写成外层 rb
    // 当 y、内层 k 当 x，等于把谱图转置了：横向变成速度、纵向变成距离，
    // 和华为那张图放在一起看方向正好是反的。
    // 注意：这里只改 QImage 的像素落点，power、IWR_RD_RAW 的 [rb][k] 矩阵
    // 以及峰值坐标（bestX=距离、bestY=速度行）都不变。
    QImage img(n, dbins, QImage::Format_RGB32);
    img.fill(Qt::black);
    // 标定模式按 SNR 着色：10·log10(p / 噪声中值) 映射到同一张 jet 色图
    // （0..60 dB）；常规预览仍是线性功率 / 本帧最大值。
    const bool dbScale = dbScale_.load(std::memory_order_relaxed);
    double bestLinear = -1.0;
    int bestX = -1;
    int bestY = -1;
    for (int k = 0; k < dbins; ++k) {
        QRgb *dst = reinterpret_cast<QRgb *>(img.scanLine(k));
        for (int rb = 0; rb < n; ++rb) {
            const double val = power.data()[size_t(rb) * size_t(dbins) + size_t(k)];
            if (!dbScale) {
                dst[rb] = jet(static_cast<float>(std::clamp(val / maxVal, 0.0, 1.0)));
            } else {
                const double snrDb = 10.0 * std::log10(std::max(val, 1e-300) / noise);
                dst[rb] = jet(static_cast<float>(std::clamp(snrDb / kCalibSnrDb, 0.0, 1.0)));
            }
            // 单调函数：线性最大值就是 dB 最大值。原来每格一次 log10
            // （16384 次/帧）纯属浪费，笔记本上这块能省下可观的 CPU。
            if (val > bestLinear) {
                bestLinear = val;
                bestX = rb;
                bestY = k;
            }
        }
    }
    const double bestDb = 10.0 * std::log10(std::max(bestLinear, 1e-12) / noise);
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

    // 更新「显示限频」用的实测耗时。这里只影响上屏节奏，不改动任何 RD 数值。
    const double computeMs = double(buildTimer.elapsed());
    {
        QMutexLocker lock(&mutex_);
        computeMsEwma_ = computeMsEwma_ <= 0.0
                             ? computeMs
                             : 0.8 * computeMsEwma_ + 0.2 * computeMs;
    }
    static int profileCount = 0;
    static const bool profile = !qgetenv("IWR_RD_PROFILE").isEmpty();
    if (profile && (++profileCount % 20 == 0)) {
        qWarning().noquote() << QStringLiteral("[IWR RD] 单帧计算 %1 ms（均值 %2 ms）")
                                    .arg(computeMs, 0, 'f', 1)
                                    .arg(computeMsEwma_, 0, 'f', 1);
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
