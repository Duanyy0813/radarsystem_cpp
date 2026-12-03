#include "RdWorker.h"

#include <QDebug>
#include <QPainter>

#include <algorithm>
#include <cmath>
#include <complex>
#include <cstring>
#include <memory>
#include <mutex>
#include <shared_mutex>
#include <unordered_map>
#include <vector>

#include <fftw3.h>

namespace
{
using Complex = std::complex<double>;
using FftwComplex = fftw_complex;
constexpr double kPi = 3.14159265358979323846;

// 采集期间 RD 预览的最小间隔（10 fps）。再快人眼也分辨不出，但每帧 FFT
// 在低配机上要占掉一个核的两三成。
constexpr int kCapturePreviewIntervalMs = 100;

// 标定模式的显示口径：以「全图的噪声中值」为 0 dB，+60 dB 以上饱和。
// 取噪声中值而不是本帧最大值，是因为关掉 MTI 后 0 m 的静止泄漏（ADC 直流 +
// 本振泄漏）比真正的目标高 20~30 dB，一旦以它为满量程，2~3 m 的角反就落在
// -30 dB 附近、几乎全黑。实测（capture_2026-11-19）：噪声中值 0 dB，各距离
// 列最大 SNR 的中位数约 39 dB、90% 分位约 50 dB，2~3 m 的目标约 +35~55 dB。
// 量程取 40 dB 时一半的距离列都会撞满量程，整幅图发白；60 dB 只让最强的
// 几个回波接近白色，背景压在黑色，目标更容易挑出来。
constexpr double kCalibSnrDb = 60.0;

// ---------------------------------------------------------------------------
// FFT 基础设施（与完整版同一套约束，见 src/ProcessingWorker.cpp 的说明）：
//   * 计划进程级共享，每个长度只建一次；
//   * 建计划持写锁、执行持读锁，两者永不重叠（FFTW 只有 execute 是线程安全的，
//     且不能与 planner 并发）；
//   * 各线程自带 fftw_malloc 缓冲，用 fftw_execute_dft 的 new-array 接口。
// ---------------------------------------------------------------------------
struct SharedFftPlan
{
    fftw_plan plan = nullptr;
    FftwComplex *planIn = nullptr;
    FftwComplex *planOut = nullptr;
};

std::shared_mutex &plannerGuard()
{
    static std::shared_mutex m;
    return m;
}

SharedFftPlan &sharedFftPlan(int n)
{
    static std::mutex createMutex;
    static std::unordered_map<int, std::unique_ptr<SharedFftPlan>> plans;

    {
        std::shared_lock<std::shared_mutex> read(plannerGuard());
        const auto it = plans.find(n);
        if (it != plans.end()) {
            return *(it->second);
        }
    }

    std::lock_guard<std::mutex> create(createMutex);
    std::unique_lock<std::shared_mutex> write(plannerGuard());
    const auto it = plans.find(n);
    if (it != plans.end()) {
        return *(it->second);
    }
    auto entry = std::make_unique<SharedFftPlan>();
    entry->planIn = static_cast<FftwComplex *>(fftw_malloc(sizeof(FftwComplex) * n));
    entry->planOut = static_cast<FftwComplex *>(fftw_malloc(sizeof(FftwComplex) * n));
    // FFTW_MEASURE 首次几毫秒，换来之后每帧上万次 FFT 的稳定加速
    entry->plan = fftw_plan_dft_1d(n, entry->planIn, entry->planOut, FFTW_FORWARD, FFTW_MEASURE);
    SharedFftPlan *raw = entry.get();
    plans.emplace(n, std::move(entry));
    return *raw;
}

struct FftBuffers
{
    int n = 0;
    FftwComplex *in = nullptr;
    FftwComplex *out = nullptr;

    explicit FftBuffers(int len) : n(len)
    {
        in = static_cast<FftwComplex *>(fftw_malloc(sizeof(FftwComplex) * n));
        out = static_cast<FftwComplex *>(fftw_malloc(sizeof(FftwComplex) * n));
    }

    ~FftBuffers()
    {
        if (in) {
            fftw_free(in);
        }
        if (out) {
            fftw_free(out);
        }
    }
};

FftBuffers &threadFftBuffers(int n)
{
    static thread_local std::unordered_map<int, std::unique_ptr<FftBuffers>> bufs;
    auto it = bufs.find(n);
    if (it == bufs.end()) {
        it = bufs.emplace(n, std::make_unique<FftBuffers>(n)).first;
    }
    return *(it->second);
}

void executeForward(int n, FftwComplex *in, FftwComplex *out)
{
    SharedFftPlan &plan = sharedFftPlan(n);
    std::shared_lock<std::shared_mutex> read(plannerGuard());
    fftw_execute_dft(plan.plan, in, out);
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
    static thread_local std::unordered_map<int, std::vector<double>> cache;
    auto it = cache.find(n);
    if (it == cache.end()) {
        it = cache.emplace(n, hanningWindow(n)).first;
    }
    return it->second;
}

// 固定雷达几何：一整帧 = 128 多普勒循环 x 24 虚拟阵元 = 3072 chirps，
// 每 chirp 128 采样。帧长是硬件常数，不从数据里学。
struct FrameGeometry
{
    int dopplerBins = RadarProtocol::kDopplerLoops;
    int virtualRx = RadarProtocol::kVirtualRx;
    int rangeSamples = 128;
    int rangeFft = 128;
    int rangeBins = 64;
    bool valid = false;
};

FrameGeometry geometryFor(const RadarFrame &frame)
{
    FrameGeometry geo;
    if (frame.chirpCount != RadarProtocol::kChirpsPerFrame || frame.sampleCount <= 0) {
        return geo;
    }
    geo.rangeSamples = frame.sampleCount;
    // 实信号采样：128 点 FFT 的前一半（0..Fs/2）才是有意义的正频率，
    // 后一半是镜像。以前补零到 256 再取前 128，等于把每个距离 bin 插值成
    // 两个（0.08 m 的"超分"分辨率）；现在按真实分辨率取 64 个 bin（0.16 m）。
    geo.rangeFft = geo.rangeSamples;
    geo.rangeBins = geo.rangeSamples / 2;
    geo.valid = geo.dopplerBins >= 8 && geo.rangeBins >= 8;
    return geo;
}

// Jet 色图：blue -> cyan -> yellow -> red
inline QRgb jetColor(float v)
{
    const float four = 4.0f * v;
    const int r = static_cast<int>(255.0f * std::clamp(std::min(four - 1.5f, -four + 4.5f), 0.0f, 1.0f));
    const int g = static_cast<int>(255.0f * std::clamp(std::min(four - 0.5f, -four + 3.5f), 0.0f, 1.0f));
    const int b = static_cast<int>(255.0f * std::clamp(std::min(four + 0.5f, -four + 2.5f), 0.0f, 1.0f));
    return qRgb(r, g, b);
}

} // namespace

RdWorker::RdWorker(QObject *parent)
    : QObject(parent)
{
}

void RdWorker::warmUpFft(int length)
{
    if (length <= 0) {
        return;
    }
    (void)sharedFftPlan(length);
}

void RdWorker::setKeepAllFrames(bool on)
{
    // 只写一个 bool：真正的裁剪发生在 processPending 里（同一线程读）
    QMutexLocker locker(&mutex_);
    keepAll_ = on;
}

void RdWorker::setMtiEnabled(bool on)
{
    mtiEnabled_.store(on, std::memory_order_relaxed);
}

void RdWorker::setDbScale(bool on)
{
    dbScale_.store(on, std::memory_order_relaxed);
}

void RdWorker::enqueueFrame(const RadarFrame &frame)
{
    bool needSchedule = false;
    {
        QMutexLocker locker(&mutex_);
        queue_.enqueue(frame);
        if (!scheduled_) {
            scheduled_ = true;
            needSchedule = true;
        }
    }
    if (needSchedule) {
        QMetaObject::invokeMethod(this, "processPending", Qt::QueuedConnection);
    }
}

void RdWorker::clear()
{
    QMutexLocker locker(&mutex_);
    // scheduled_ 保持 true：processPending 下一次进来发现空队列会自己复位；
    // 只清队列即可，不必打断可能正在进行的那一帧计算。
    queue_.clear();
}

void RdWorker::processPending()
{
    // 一次调度把队列里能算的都算完，避免每帧一次跨线程往返
    for (;;) {
        RadarFrame frame;
        bool keepAll = false;
        {
            QMutexLocker locker(&mutex_);
            if (queue_.isEmpty()) {
                scheduled_ = false;
                return;
            }
            keepAll = keepAll_;
            if (!keepAll_) {
                // 实时优先：处理跟不上时丢掉旧帧，界面永远显示最新画面。
                // 采集期间 keepAll_ 为 true，一帧都不丢。
                while (queue_.size() > 1) {
                    queue_.dequeue();
                }
            }
            frame = queue_.dequeue();
        }

        if (frame.realSamples.isEmpty()) {
            continue;
        }
        // 采集期间 RD 谱图只是预览：落盘用的是原始串口字节 + 帧时间戳 +
        // chirp/采样数，谱图本身不进文件。这里把预览压到 ≥100 ms 一帧，
        // 跳过的帧仍然照常 emit（对齐/录像一帧不少），FFT 少算一大半。
        // 进入/退出采集时重置节拍，保证切换后第一帧立刻出图。
        if (keepAll != previewInCapture_) {
            previewInCapture_ = keepAll;
            lastPreviewValid_ = false;
        }
        const bool previewDue = !keepAll || !lastPreviewValid_
                                || lastPreview_.elapsed() >= kCapturePreviewIntervalMs;
        QImage rd;
        if (previewDue) {
            rd = buildRd(frame);
            if (lastPreviewValid_) {
                lastPreview_.restart();
            } else {
                lastPreview_.start();
                lastPreviewValid_ = true;
            }
        }
        emit frameProcessed(rd, frame.timestamp.toMSecsSinceEpoch(),
                            frame.chirpCount, frame.sampleCount);
    }
}

QImage RdWorker::buildRd(const RadarFrame &frame) const
{
    const FrameGeometry geo = geometryFor(frame);
    if (!geo.valid) {
        QImage bad(128, 128, QImage::Format_RGB32);
        bad.fill(qRgb(30, 10, 10));
        QPainter p(&bad);
        p.setPen(Qt::white);
        p.drawText(8, 24, QStringLiteral("invalid frame"));
        p.drawText(8, 44, QStringLiteral("chirps=%1").arg(frame.chirpCount));
        p.drawText(8, 64, QStringLiteral("samples=%1").arg(frame.sampleCount));
        p.end();
        return bad;
    }

    const int kDoppler = geo.dopplerBins;      // 128
    const int kVirtualRx = geo.virtualRx;      // 24
    const int kRangeSamples = geo.rangeSamples; // 128
    const int kRangeFft = geo.rangeFft;         // 128（与采样数一致，不补零）
    const int kRangeBins = geo.rangeBins;       // 64（实信号只取前一半）

    // ---- 1) 距离 FFT ----
    // Python 等价：chirps.reshape(d, vr, s) * range_win → fft(n=128)[:64]
    //
    // 实信号采样的频谱前后对称，只有前一半（0..Fs/2）是有意义的正频率；
    // 取 128 点 FFT 的前 64 个 bin，每个 bin 对应真实分辨率，不做补零超分。
    //
    // 缓冲布局是 [vr][r][d]（多普勒维连续）而不是自然顺序的 [d][vr][r]：
    // 后面最热的一步是沿多普勒轴做 3072 次 128 点 FFT，自然布局下每次要按
    // 24*128*16 B ≈ 49 KB 的跨步取 128 个数，全部落到 cache 外；换成本布局后
    // 每次取的是连续 2 KB。代价是距离 FFT 的结果要跨步写回（同样 128 次），
    // 但距离 FFT 本身比多普勒 FFT 便宜得多，总体更快。慢时间去均值也顺带
    // 变成连续访问。
    std::vector<Complex> cube(size_t(kDoppler) * kVirtualRx * kRangeBins);
    FftBuffers &rbuf = threadFftBuffers(kRangeFft);
    const std::vector<double> &rangeWin = cachedHann(kRangeSamples);
    const double *samples = frame.realSamples.constData();
    const qsizetype sampleTotal = frame.realSamples.size();

    const auto cubeIndex = [kRangeBins, kDoppler](int vr, int r, int d) {
        return (size_t(vr) * kRangeBins + r) * kDoppler + d;
    };

    for (int c = 0; c < kDoppler * kVirtualRx; ++c) {
        const int d = c / kVirtualRx;
        const int vr = c % kVirtualRx;
        const qsizetype base = qsizetype(c) * kRangeSamples;
        // 加窗直接写进 FFTW 的输入缓冲（省掉两次 vector 往返）
        for (int s = 0; s < kRangeSamples; ++s) {
            const qsizetype idx = base + s;
            rbuf.in[s][0] = (idx < sampleTotal) ? samples[idx] * rangeWin[s] : 0.0;
            rbuf.in[s][1] = 0.0;
        }
        executeForward(kRangeFft, rbuf.in, rbuf.out);

        for (int r = 0; r < kRangeBins; ++r) {
            cube[cubeIndex(vr, r, d)] = Complex(rbuf.out[r][0], rbuf.out[r][1]);
        }
    }

    // ---- 2) 慢时间（可选去均值 MTI）+ 多普勒加窗 ----
    // 标定模式关闭 MTI：静止目标（角反）必须留在零速行；huawei.dat 落盘的是
    // 原始整帧，与这里是否做 MTI 无关。
    const std::vector<double> &dopplerWin = cachedHann(kDoppler);
    const bool mti = mtiEnabled_.load(std::memory_order_relaxed);
    for (int vr = 0; vr < kVirtualRx; ++vr) {
        for (int r = 0; r < kRangeBins; ++r) {
            Complex *line = cube.data() + cubeIndex(vr, r, 0);
            if (!mti) {
                for (int d = 0; d < kDoppler; ++d) {
                    line[d] *= dopplerWin[d];
                }
                continue;
            }
            Complex mean(0.0, 0.0);
            for (int d = 0; d < kDoppler; ++d) {
                mean += line[d];
            }
            mean /= static_cast<double>(kDoppler);
            for (int d = 0; d < kDoppler; ++d) {
                line[d] = (line[d] - mean) * dopplerWin[d];
            }
        }
    }

    // ---- 3) 多普勒 FFT + fftshift + 累加功率 ----
    // 这里没有发射阵元相位补偿：因子模为 1，乘不乘都不改变 |X|²，
    // 而 RD 谱只累加功率（点云版为了 DOA 才需要复相位）。
    FftBuffers &dbuf = threadFftBuffers(kDoppler);
    std::vector<double> rdMap(size_t(kDoppler) * kRangeBins, 0.0);
    const int half = kDoppler / 2;
    for (int vr = 0; vr < kVirtualRx; ++vr) {
        for (int r = 0; r < kRangeBins; ++r) {
            const Complex *line = cube.data() + cubeIndex(vr, r, 0);
            for (int d = 0; d < kDoppler; ++d) {
                dbuf.in[d][0] = line[d].real();
                dbuf.in[d][1] = line[d].imag();
            }
            executeForward(kDoppler, dbuf.in, dbuf.out);
            double *col = rdMap.data() + r;
            for (int d = 0; d < kDoppler; ++d) {
                const int shiftD = (d + half) % kDoppler;
                const double re = dbuf.out[d][0];
                const double im = dbuf.out[d][1];
                col[size_t(shiftD) * kRangeBins] += re * re + im * im;
            }
        }
    }

    // 全局最大值：循环外一次扫完（比逐格比较快，也更好向量化）。
    // 下界 1e-12 与完整版一致，保证全零帧的归一化行为相同。
    const double maxVal = std::max(1e-12, *std::max_element(rdMap.begin(), rdMap.end()));
    if (!std::isfinite(maxVal) || maxVal <= 0.0) {
        QImage bad(128, 128, QImage::Format_RGB32);
        bad.fill(qRgb(40, 0, 0));
        return bad;
    }

    // ---- 4) 归一化 + 着色，合成一遍直写 scanLine ----
    // 除法而不是乘倒数：与完整版 rdMap/maxVal 逐位相同，避免最后一位 ulp
    // 差异让个别像素换一档颜色
    //
    // 常规预览按线性功率 / 本帧最大值着色；标定模式改按 SNR：
    // 10·log10(p / 噪声中值)，0 dB..+60 dB 映射到同一张 jet 色图。角反这类
    // 强静止回波比背景高 30 dB 以上，会落在红/黄段；线性刻度下它们会被
    // 0 m 的静止泄漏压成近黑。log10 与中值统计只发生在标定模式。
    const bool dbScale = dbScale_.load(std::memory_order_relaxed);
    double noise = 1.0;
    if (dbScale) {
        std::vector<double> samples(rdMap);
        const auto mid = samples.begin() + samples.size() / 2;
        std::nth_element(samples.begin(), mid, samples.end());
        noise = std::max(*mid, 1e-12);
    }
    QImage img(kRangeBins, kDoppler, QImage::Format_RGB32);
    for (int d = 0; d < kDoppler; ++d) {
        auto *line = reinterpret_cast<QRgb *>(img.scanLine(d));
        const double *row = rdMap.data() + size_t(d) * kRangeBins;
        for (int r = 0; r < kRangeBins; ++r) {
            if (!dbScale) {
                line[r] = jetColor(static_cast<float>(std::clamp(row[r] / maxVal, 0.0, 1.0)));
                continue;
            }
            const double snrDb = 10.0 * std::log10(std::max(row[r], 1e-300) / noise);
            line[r] = jetColor(static_cast<float>(std::clamp(snrDb / kCalibSnrDb, 0.0, 1.0)));
        }
    }
    return img;
}
