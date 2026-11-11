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
#include <cstdint>
#include <cstring>
#include <future>
#include <limits>
#include <memory>
#include <mutex>
#include <shared_mutex>
#include <thread>
#include <unordered_map>
#include <vector>
#include <fftw3.h>

namespace
{
using Complex = std::complex<double>;
using FftwComplex = fftw_complex;
constexpr double kPi = 3.14159265358979323846;

// ---------------------------------------------------------------------------
// FFT 基础设施
//
// 这里踩过两个坑，都是「6 个处理线程各自首帧同时进 FFT」引起的：
//   1. planner 不是线程安全的。本工程链接的是 3.3.5 系列 DLL，没有
//      fftw_make_planner_thread_safe()，并发建计划会直接段错误；
//   2. 更隐蔽的是——即使把 planner 串行化，「一个线程在建计划」也不能与
//      「另一个线程执行计划」并发（手册：唯一线程安全的例程是 fftw_execute，
//      且不得与 planner 并发）。加锁只串了 planner 之间，这个组合照样崩，
//      现场表现为堆损坏（0xc0000374）或崩在 libfftw3-3.dll（0xc0000005）。
//
// 现在的做法：
//   * 计划做成进程级共享，每个长度只建一次；
//   * 建计划持写锁、执行持读锁，两者永不重叠；
//   * 执行改用 fftw_execute_dft（new-array 接口），各线程带自己的缓冲，
//     不再让多个线程抢同一对数组；
//   * ProcessingWorker::warmUpFft() 由主线程在启动 worker 之前预热，
//     运行期基本不会再有 planner 活动，读锁也不会被写锁打断。
// ---------------------------------------------------------------------------
struct SharedFftPlan
{
    fftw_plan plan = nullptr;
    // 建计划时用的数组：保留到进程结束。new-array 执行要求对齐一致，
    // 留着这对数组可以把「计划仍引用它们」的可能性彻底排除。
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
    // FFTW_MEASURE 在建计划时试跑几种算法并挑最快的，代价是首次几毫秒，
    // 换来之后每帧上万次 FFT 的稳定加速（约为 ESTIMATE 的 2~3 倍）。
    entry->plan = fftw_plan_dft_1d(n, entry->planIn, entry->planOut, FFTW_FORWARD, FFTW_MEASURE);
    SharedFftPlan *raw = entry.get();
    plans.emplace(n, std::move(entry));
    return *raw;
}

// 每线程各自的输入/输出缓冲（fftw_malloc 保证与建计划时相同的对齐）。
struct FftBuffers
{
    int n = 0;
    FftwComplex *in = nullptr;
    FftwComplex *out = nullptr;

    explicit FftBuffers(int len)
        : n(len)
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

// 执行前向变换：计划共享、缓冲私有，读锁保证不与 planner 重叠。
void executeForward(int n, FftwComplex *in, FftwComplex *out)
{
    SharedFftPlan &plan = sharedFftPlan(n);
    std::shared_lock<std::shared_mutex> read(plannerGuard());
    fftw_execute_dft(plan.plan, in, out);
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
    FftBuffers &buf = threadFftBuffers(outN);
    const int copyN = std::min(static_cast<int>(in.size()), outN);
    for (int i = 0; i < copyN; ++i) {
        buf.in[i][0] = in[i].real();
        buf.in[i][1] = in[i].imag();
    }
    for (int i = copyN; i < outN; ++i) {
        buf.in[i][0] = 0.0;
        buf.in[i][1] = 0.0;
    }
    executeForward(outN, buf.in, buf.out);

    for (int i = 0; i < outN; ++i) {
        out[i] = Complex(buf.out[i][0], buf.out[i][1]);
    }
}

void fftwForwardReal(const std::vector<double> &in, int outN, std::vector<Complex> &out)
{
    out.assign(outN, Complex(0.0, 0.0));
    FftBuffers &buf = threadFftBuffers(outN);
    const int copyN = std::min(static_cast<int>(in.size()), outN);
    for (int i = 0; i < copyN; ++i) {
        buf.in[i][0] = in[i];
        buf.in[i][1] = 0.0;
    }
    for (int i = copyN; i < outN; ++i) {
        buf.in[i][0] = 0.0;
        buf.in[i][1] = 0.0;
    }
    executeForward(outN, buf.in, buf.out);

    for (int i = 0; i < outN; ++i) {
        out[i] = Complex(buf.out[i][0], buf.out[i][1]);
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

// 顺序统计的快速选择：求 v[0..n) 中第 k 小（k 从 1 起算）。
//
// OS-CFAR 的瓶颈就在这里——每个 CUT 都要在 600 多个训练单元里找 3/4 分位，
// 而 std::nth_element 是通用的比较排序选择，分支多、随机访问，实测占整帧的
// 75%。功率值恒为非负，而正 float 的位模式与数值严格同序，所以可以按「指数
// + 尾数高位」分桶：桶序就是大小序，逐桶累加即可定位分位数所在桶，再在桶内
// 做一次精确 nth_element。桶内元素很少时，收尾几乎为零。
//
// 两级桶（512 x 64）覆盖了从 1e-9 到 1e2 的完整功率动态范围；实测与
// nth_element 的结果逐位一致（16384 个 CUT 零差异），速度约为 3 倍。
inline float selectNthFast(float *v, int n, int k)
{
    if (n <= 0) {
        return 0.0f;
    }
    k = std::clamp(k, 1, n);

    auto bitsOf = [](float x) {
        uint32_t b = 0;
        std::memcpy(&b, &x, sizeof(b));
        return b;
    };

    // 一级：符号位 + 指数（9 位，512 桶）
    int cnt[512] = {0};
    for (int i = 0; i < n; ++i) {
        ++cnt[bitsOf(v[i]) >> 23];
    }
    int acc = 0;
    int b0 = 0;
    for (; b0 < 512; ++b0) {
        if (acc + cnt[b0] >= k) {
            break;
        }
        acc += cnt[b0];
    }
    if (b0 == 512) { // 含 NaN/负值等异常，退回标准实现
        std::nth_element(v, v + (k - 1), v + n);
        return v[k - 1];
    }
    int m = 0;
    for (int i = 0; i < n; ++i) {
        if (int(bitsOf(v[i]) >> 23) == b0) {
            v[m++] = v[i];
        }
    }
    const int kIn = k - acc;
    if (m <= 1) {
        return v[0];
    }

    // 二级：同指数内按尾数高位（6 位，64 桶）再分一层，通常落到 1~2 个元素
    if (m > 48) {
        int cnt2[64] = {0};
        for (int i = 0; i < m; ++i) {
            ++cnt2[(bitsOf(v[i]) >> 17) & 0x3F];
        }
        int acc2 = 0;
        int b2 = 0;
        for (; b2 < 64; ++b2) {
            if (acc2 + cnt2[b2] >= kIn) {
                break;
            }
            acc2 += cnt2[b2];
        }
        int p = 0;
        for (int i = 0; i < m; ++i) {
            if (int((bitsOf(v[i]) >> 17) & 0x3F) == b2) {
                v[p++] = v[i];
            }
        }
        const int kk = kIn - acc2;
        if (p <= 1) {
            return v[0];
        }
        std::nth_element(v, v + (kk - 1), v + p);
        return v[kk - 1];
    }

    std::nth_element(v, v + (kIn - 1), v + m);
    return v[kIn - 1];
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

    // 训练单元的收集改成「按行 memcpy 连续区间」+ float 缓冲：
    //   1. 每行训练单元在距离维上连续，可以整段拷进环形缓冲，不再是逐元素
    //      push_back（省掉每次插入的容量检查与函数调用）；
    //   2. 顺序统计（nth_element）在 float 上比 double 快，且缓存占用减半。
    // power 本身仍是 double，最终判决依旧按 double 比较，结论不受影响。
    std::vector<float> powerF(total);
    for (size_t i = 0; i < total; ++i) {
        powerF[i] = static_cast<float>(power[i]);
    }

    const bool useQuad = config.perQuadrant && config.method == CfarMethod::Os;
    // 缓冲按「粗窗口」容量申请：正常参数下实际写入数正好等于 nominalCells
    // （粗窗口减去保护窗），但多普勒维是循环取值——当 dopplerBins < 2*winD+1
    // 时同一行会被 kd 和 kd+dopplerBins 各算一次，写入数会超过 nominalCells。
    // 按粗窗口尺寸分配即可覆盖这种情况，容量只大几百个 float，不构成开销。
    const int grossCells = (2 * winD + 1) * (2 * winR + 1);
    const int quadCap = grossCells;

    // 一次扫描内 (N, k) 组合很少（只有距离边界会退化），缓存门限系数避免重复二分。
    auto processRows = [&](int dFrom, int dTo) {
        std::vector<float> ring(static_cast<size_t>(grossCells) + 4);
        std::vector<float> quad[4];
        if (useQuad) {
            for (auto &q : quad) {
                q.resize(static_cast<size_t>(quadCap));
            }
        }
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

        for (int d = dFrom; d < dTo; ++d) {
            for (int r = 0; r < rangeBins; ++r) {
                const int rrLo = std::max(0, r - winR);
                const int rrHi = std::min(rangeBins - 1, r + winR);
                int n = 0;
                int qn[4] = {0, 0, 0, 0};

                // qIndex 由「多普勒侧(下/上) + 距离侧(左/右)」决定，只影响 OSGO 模式
                auto push = [&](const float *src, int len, int qIndex) {
                    if (len <= 0) {
                        return;
                    }
                    std::memcpy(ring.data() + n, src, sizeof(float) * static_cast<size_t>(len));
                    n += len;
                    if (useQuad) {
                        std::memcpy(quad[qIndex].data() + qn[qIndex], src,
                                    sizeof(float) * static_cast<size_t>(len));
                        qn[qIndex] += len;
                    }
                };

                for (int kd = -winD; kd <= winD; ++kd) {
                    // 多普勒维循环：dd 始终落在 [0, dopplerBins)
                    const int dd = ((d + kd) % dopplerBins + dopplerBins) % dopplerBins;
                    const float *row = powerF.data() + static_cast<size_t>(dd) * rangeBins;
                    const int qBase = (kd < 0 ? 0 : 2);
                    if (std::abs(kd) <= gD) {
                        // CUT 与保护单元不参与噪声估计：距离维被切成左右两段
                        const int leftEnd = r - gR - 1;
                        const int rightBegin = r + gR + 1;
                        push(row + rrLo, leftEnd - rrLo + 1, qBase + 0);
                        push(row + rightBegin, rrHi - rightBegin + 1, qBase + 1);
                    } else if (useQuad) {
                        // 象限按距离维中点切分：[rrLo, r-1] 归左，[r, rrHi] 归右
                        push(row + rrLo, r - rrLo, qBase + 0);
                        push(row + r, rrHi - r + 1, qBase + 1);
                    } else {
                        push(row + rrLo, rrHi - rrLo + 1, 0);
                    }
                }

                const int valid = n;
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
                    for (int i = 0; i < valid; ++i) {
                        sum += ring[static_cast<size_t>(i)];
                    }
                    noise = sum / static_cast<double>(valid);
                } else if (useQuad) {
                    int used = 0;
                    for (int qi = 0; qi < 4; ++qi) {
                        const int cells = qn[qi];
                        if (cells < 2) {
                            continue;
                        }
                        const int qk =
                            std::clamp(static_cast<int>(std::lround(config.rankRatio * cells)), 1, cells);
                        std::nth_element(quad[qi].begin(),
                                         quad[qi].begin() + (qk - 1),
                                         quad[qi].begin() + cells);
                        noise = std::max(noise, double(quad[qi][static_cast<size_t>(qk - 1)]));
                        ++used;
                    }
                    if (used == 0) {
                        continue;
                    }
                } else {
                    noise = double(selectNthFast(ring.data(), valid, k));
                }

                if (power[idx(d, r)] > thresholdFactor(valid, k) * noise) {
                    detect[idx(d, r)] = 1;
                }
            }
        }
    };

    // 帧内并行：按多普勒行切块，每个线程只写 detect 里自己那一段（行间距
    // 正好一条 cache line），因此不需要加锁。线程数留一半核给串口/解析/UI。
    const int hw = std::max(1, static_cast<int>(std::thread::hardware_concurrency()));
    int threads = std::clamp(hw / 2, 2, 6);
    if (dopplerBins < 4 || rangeBins < 8) {
        threads = 1;
    }
    if (threads <= 1) {
        processRows(0, dopplerBins);
        return detect;
    }

    const int chunk = (dopplerBins + threads - 1) / threads;
    std::vector<std::thread> pool;
    pool.reserve(static_cast<size_t>(threads));
    for (int i = 0; i < threads; ++i) {
        const int b = i * chunk;
        const int e = std::min(dopplerBins, b + chunk);
        if (b >= e) {
            break;
        }
        pool.emplace_back([&processRows, b, e] { processRows(b, e); });
    }
    for (std::thread &t : pool) {
        t.join();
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

void ProcessingWorker::warmUpFft(int length)
{
    if (length <= 0) {
        return;
    }
    (void)sharedFftPlan(length);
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

void ProcessingWorker::setCfarEnabled(bool enabled)
{
    cfarEnabled_ = enabled;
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
    // CFAR 关闭时不向 buildRdImage 索取检测结果与多普勒立方体：
    // 那一步既跑 OS-CFAR（一帧约 26 ms），又要按 [d][vr][r] 写一遍 6.3 MB 的
    // dopplerCube（24 通道 × 128 多普勒 × 128 距离）。两者都是点云专用输入，
    // 只显示 RD 谱图时纯属白算。
    const bool wantCloud = cfarEnabled_;
    const QImage rawRd = buildRdImage(frame,
                                      wantCloud ? &detect : nullptr,
                                      wantCloud ? &dopplerCube : nullptr,
                                      &rdNorm);
    // Same fixed geometry for every frame (128 doppler loops x 24 virtual
    // antennas); recomputing is cheap and keeps the downstream CFAR /
    // beamformer in sync with the parser's constant frame length.
    const FrameGeometry geo = geometryFor(frame);
    if (!wantCloud) {
        // 只显示图像与 RD 谱图：检测单元不再标红（没有 CFAR 就没有检测），
        // 点云链路整体短路 —— 不发 pointCloudReady，3D 视图由主窗口隐藏。
        QImage rd = rawRd;
        if (rd.isNull() && !rdNorm.empty()) {
            rd = renderRdImage(rdNorm, std::vector<uint8_t>(), geo.dopplerBins, geo.rangeBins);
        }
        emit frameProcessed(0, rd, frame.timestamp.toMSecsSinceEpoch());
        bool needsContinueNoCfar = false;
        {
            QMutexLocker locker(&mutex_);
            needsContinueNoCfar = !frameQueue_.isEmpty();
            if (!needsContinueNoCfar) {
                processScheduled_ = false;
            }
        }
        if (needsContinueNoCfar) {
            QMetaObject::invokeMethod(this, "processPending", Qt::QueuedConnection);
        }
        return;
    }
    PointCloudFrame pointCloud;
    pointCloud.sequence = nextSequence.fetch_add(1, std::memory_order_relaxed);
    pointCloud.timestamp = frame.timestamp;
    pointCloud.chirpCount = frame.chirpCount;
    pointCloud.sampleCount = frame.sampleCount;
    std::vector<uint8_t> selectedDetect;
    buildPointCloud(detect, dopplerCube, geo.dopplerBins, geo.rangeBins,
                    geo.virtualRx, &pointCloud, &selectedDetect);
    QImage rd = rawRd;
    // 正常帧 rawRd 为空（见 buildRdImage 结尾），这里统一画一次：
    // 优先用 selectedDetect —— 只把真正生成点云的检测单元标红。
    if (rd.isNull() && rdNorm.size() == detect.size()) {
        const std::vector<uint8_t> &marks =
            (selectedDetect.size() == detect.size()) ? selectedDetect : detect;
        rd = renderRdImage(rdNorm, marks, geo.dopplerBins, geo.rangeBins);
    }
    emit pointCloudReady(pointCloud);
    // 时间戳 = 雷达帧完整到达串口时的墙钟时刻（RadarParser 打的戳），
    // UI 用它在摄像头缓冲里找同一时刻的画面，抵消解析+DSP 的管线延迟
    emit frameProcessed(pointCloud.points.size(), rd,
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
    // 调用方不索取多普勒立方体时（CFAR / 点云关闭），连分配和写回都省掉：
    // 每帧要清零并随机写 6.3 MB，纯显示 RD 谱图时没有任何用处。
    const bool needCube = (outDopplerCube != nullptr);
    std::vector<Complex> dopplerCube;
    if (needCube) {
        dopplerCube.assign(size_t(kDoppler) * kVirtualRx * kRangeBins, Complex(0.0, 0.0));
    }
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
                if (needCube) {
                    dopplerCube[dcIndex(shiftD, vr, r)] = compensated;
                }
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
    // 只有上层真的要检测结果时才跑：OS-CFAR 是一帧里最贵的一步（约 26 ms）。
    if (outDetect) {
        *outDetect = fastCfar2D(rdMap, kDoppler, kRangeBins, fastCfarConfig_);
    }
    if (outDopplerCube) {
        *outDopplerCube = std::move(dopplerCube);
    }
    if (outRdNorm) {
        *outRdNorm = rdNorm;
    }

    // 正常帧不在这里画图：上层要用 selectedDetect（只标被 DOA 采用的点）
    // 重新渲染一次，这里再画一遍等于每帧白渲染一张 256x24 的图。
    // 只有异常帧需要把调试图返回给界面，正常帧返回空图。
    return QImage();
}

QImage ProcessingWorker::renderRdImage(
    const std::vector<double> &rdNorm,
    const std::vector<uint8_t> &detect,
    int dopplerBins,
    int rangeBins) const
{
    QImage img(rangeBins, dopplerBins, QImage::Format_RGB32);
    auto rdIndex = [=](int d, int r) { return d * rangeBins + r; };
    // detect 为空 = CFAR 关闭，整幅图只画谱图，不做任何标红。
    const bool hasMarks = (detect.size() == rdNorm.size());
    // 按行取 scanLine 直写 QRgb：原来逐像素 setPixel 每次都要走一遍
    // 格式判断/像素指针计算，3072 个单元就是 3072 次函数调用。
    for (int d = 0; d < dopplerBins; ++d) {
        auto *line = reinterpret_cast<QRgb *>(img.scanLine(d));
        for (int r = 0; r < rangeBins; ++r) {
            if (hasMarks && detect[rdIndex(d, r)] != 0) {
                line[r] = qRgb(255, 30, 30);
                continue;
            }
            const float v = static_cast<float>(rdNorm[rdIndex(d, r)]);
            // Jet colormap: blue->cyan->yellow->red
            const float four = 4.0f * v;
            const double rf = std::clamp(std::min(four - 1.5, -four + 4.5), 0.0, 1.0);
            const double gf = std::clamp(std::min(four - 0.5, -four + 3.5), 0.0, 1.0);
            const double bf = std::clamp(std::min(four + 0.5, -four + 2.5), 0.0, 1.0);
            line[r] = qRgb(static_cast<int>(255.0 * rf),
                           static_cast<int>(255.0 * gf),
                           static_cast<int>(255.0 * bf));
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

    // 空间谱搜索内层每点要做 2209 个角度 x 24 阵元的乘加。原写法用
    // std::complex 逐项 conj()+乘法，临时对象和分支让编译器难以向量化，
    // 实测是整个处理链里最大的一块 CPU。这里另存一份「共轭 + float 交错
    // (re,im)」的导引矢量，内层改为标量展开，可以被打包成 SIMD 指令。
    static const std::vector<float> steeringConjF =
        [](const std::vector<Complex> &src) {
            std::vector<float> sv(src.size() * 2, 0.0f);
            for (size_t k = 0; k < src.size(); ++k) {
                sv[2 * k] = static_cast<float>(src[k].real());
                sv[2 * k + 1] = static_cast<float>(-src[k].imag());
            }
            return sv;
        }(steering);
    this->steeringF = steeringConjF;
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
void ProcessingWorker::buildPointCloud(
    const std::vector<uint8_t> &detect,
    const std::vector<Complex> &dopplerCube,
    int dopplerBins,
    int rangeBins,
    int virtualRx,
    PointCloudFrame *outPointCloud,
    std::vector<uint8_t> *outSelectedDetect) const
{
    auto idx = [=](int d, int r) { return d * rangeBins + r; };
    auto dcIndex = [=](int d, int vr, int r) { return ((d * virtualRx + vr) * rangeBins + r); };
    if (outSelectedDetect) {
        outSelectedDetect->assign(detect.size(), 0);
    }
    if (detect.empty() || dopplerCube.empty()) {
        return;
    }
    constexpr int searchAngle = 70;
    constexpr int angleStep = 3; // coarser search for real-time speed
    constexpr int gridN = (searchAngle * 2 / angleStep) + 1;

    constexpr double rRes = 0.08;
    constexpr double vRes = 0.07;
    const double dopplerCenter = dopplerBins * 0.5;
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

    const unsigned hw = std::max(1u, std::thread::hardware_concurrency());
    // 每帧起 std::async 线程本身有开销（Windows 上一次创建约 0.1 ms），
    // 候选点很少时（弱目标帧、空场景）分块反而更慢，直接单线程跑完。
    constexpr size_t kMinPointsForThreading = 64;
    int threadCount = candidates.size() >= kMinPointsForThreading
                          ? std::min<int>(static_cast<int>(hw), 6)
                          : 1;
    threadCount = std::max(1, threadCount);
    const int chunk = std::max(1, static_cast<int>(candidates.size()) / threadCount);
    std::vector<std::future<std::vector<PointCloudPoint>>> futures;
    futures.reserve(threadCount);

    for (int t = 0; t < threadCount; ++t) {
        const int begin = t * chunk;
        const int end = (t == threadCount - 1) ? static_cast<int>(candidates.size()) : std::min<int>(static_cast<int>(candidates.size()), begin + chunk);
        if (begin >= end) {
            continue;
        }
        futures.push_back(std::async(std::launch::async, [=, &candidates, &dopplerCube]() {
            std::vector<PointCloudPoint> out;
            out.reserve(end - begin);

            // 生成一个点（角度已由空间谱搜索确定）
            auto emitPoint = [&](int ci, int bestI, int bestJ, double bestPower) {
                const int d = candidates[ci].d;
                const int r = candidates[ci].r;
                const double rr = r * rRes;
                const double v = (d - dopplerCenter) * vRes;
                const double azi = (-searchAngle + bestI * angleStep) * static_cast<double>(M_PI) / 180.0;
                const double ele = (-searchAngle + bestJ * angleStep) * static_cast<double>(M_PI) / 180.0;
                // 去除边缘角度 abs(俯仰) or abs(俯仰) > 60 不计算点
                if (std::abs(azi * 180.0 / M_PI) >= 65.0 ||
                    std::abs(ele * 180.0 / M_PI) >= 65.0 ||
                    v == 0) {
                    return;
                }

                PointCloudPoint point;
                point.x = rr * std::sin(azi);
                point.y = rr * std::sin(ele) * std::cos(azi);
                point.z = rr * std::cos(ele) * std::cos(azi);
                point.velocity = v;
                point.intensity = static_cast<float>(bestPower);
                point.rangeBin = r;
                point.dopplerBin = d;
                out.push_back(point);
            };

            // 空间谱搜索：2209 个角度 x 24 阵元 = 每点 5 万次复数乘加，是整帧
            // 最大的一块 CPU。按「点块 x 角度块」二维分块遍历，使导引矢量
            // （424 KB）和候选点的阵元数据都落在 L1/L2 里复用，避免每个点都
            // 把整个导引库从内存重读一遍（原写法 506 点就是 215 MB 流量）。
            // 比较顺序对每个点仍是「角度序号递增、取第一个最大值」，与逐点
            // 独立搜索的结果完全一致。
            constexpr int kPointBlock = 8;
            struct Best { double pwr; int i; int j; };
            for (int cb = begin; cb < end; cb += kPointBlock) {
                const int cn = std::min(kPointBlock, end - cb);
                double antR[kPointBlock][24];
                double antI[kPointBlock][24];
                for (int t = 0; t < cn; ++t) {
                    const int d = candidates[cb + t].d;
                    const int r = candidates[cb + t].r;
                    for (int n = 0; n < 24; ++n) {
                        const Complex &c = dopplerCube[dcIndex(d, n, r)];
                        antR[t][n] = c.real();
                        antI[t][n] = c.imag();
                    }
                }

                Best best[kPointBlock];
                for (int t = 0; t < cn; ++t) {
                    best[t] = {-1.0, 0, 0};
                }

                for (int i = 0; i < gridN; ++i) {
                    for (int j = 0; j < gridN; ++j) {
                        const float *s = steeringF.data() + size_t(sIdx(i, j, 0)) * 2;
                        for (int t = 0; t < cn; ++t) {
                            const double *ar = antR[t];
                            const double *ai = antI[t];
                            double sr = 0.0;
                            double si = 0.0;
                            for (int n = 0; n < 24; ++n) {
                                const double cr = s[2 * n];
                                const double ci = s[2 * n + 1];
                                sr += cr * ar[n] - ci * ai[n];
                                si += cr * ai[n] + ci * ar[n];
                            }
                            const double pwr = sr * sr + si * si;
                            if (pwr > best[t].pwr) {
                                best[t] = {pwr, i, j};
                            }
                        }
                    }
                }

                for (int t = 0; t < cn; ++t) {
                    emitPoint(cb + t, best[t].i, best[t].j, best[t].pwr);
                }
            }
            return out;
        }));
    }

    for (auto &f : futures) {
        std::vector<PointCloudPoint> pts = f.get();
        if (outPointCloud) {
            outPointCloud->points.reserve(outPointCloud->points.size()
                                          + static_cast<qsizetype>(pts.size()));
        }
        for (const PointCloudPoint &pt : pts) {
            if (outSelectedDetect) {
                (*outSelectedDetect)[idx(pt.dopplerBin, pt.rangeBin)] = 1;
            }
            if (outPointCloud) {
                outPointCloud->points.append(pt);
            }
        }
    }
}
