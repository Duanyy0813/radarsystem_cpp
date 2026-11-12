// FrameClock 的离线自检：不依赖 Qt、不需要摄像头。
//   g++ -std=c++17 -O2 -I.. frameclock_test.cpp -o frameclock_test
// 目的：证明"用设备时间戳 + 滑窗拟合"能把对齐误差压到半个帧周期以内，
// 而"到达时刻"做不到（这正是现场第一帧/个别帧偏差超理论值的来源）。
#include "../src/FrameClock.h"

#include <cmath>
#include <cstdio>
#include <random>
#include <vector>

namespace {

// 衡量的是「帧与帧之间时间轴的稳定性」，不是绝对偏置：
// 传感器真正曝光到驱动产出之间有几十毫秒的固定延迟，手里没有任何硬件同步源
// 能测出它，它只会变成一个所有帧共有的常数偏置（对"哪一帧视频配哪一帧雷达"
// 的相对关系没有影响）。所以统计前先扣掉均值。
struct Stat
{
    double peakToPeak = 0.0; // 去均值后的最大最小差：帧间抖动 + 漂移
    double rms = 0.0;        // 去均值后的 RMS
    double bias = 0.0;       // 平均偏置（常数项，仅供参考）
};

// 模拟一台相机：真实帧周期 realPeriod，设备时间戳按 nominalPeriod 打（正是
// "相机跑 30.15fps、WMF 按 30.00 打戳"这种情形），到达时刻 = 真实时刻 + 固定
// 传输延迟 + 抖动。
void run(double realPeriodMs, double nominalPeriodMs, int frames, Stat *rawErr, Stat *clockErr,
         double *drift)
{
    FrameClock clock;
    std::mt19937 rng(12345);
    std::uniform_real_distribution<double> jitter(-8.0, 8.0);

    std::vector<double> raw;
    std::vector<double> clk;
    raw.reserve(frames);
    clk.reserve(frames);
    const double t0 = 1.794491204000e12;

    for (int i = 0; i < frames; ++i) {
        const double truthMs = t0 + i * realPeriodMs;               // 真实采集时刻
        const double devUs = (i * nominalPeriodMs) * 1000.0;         // 设备戳：标称周期
        const double arrival = truthMs + 40.0 + jitter(rng);         // 到达墙钟
        const double mapped = double(clock.toWallMs(std::int64_t(devUs), std::int64_t(arrival)));
        raw.push_back(arrival - truthMs);
        clk.push_back(mapped - truthMs);
    }

    auto summarize = [&](std::vector<double> &v, int from) {
        double sum = 0.0;
        for (int i = from; i < int(v.size()); ++i) {
            sum += v[size_t(i)];
        }
        const double mean = sum / double(v.size() - size_t(from));
        double lo = 1e30;
        double hi = -1e30;
        double sq = 0.0;
        for (int i = from; i < int(v.size()); ++i) {
            const double d = v[size_t(i)] - mean;
            lo = std::fmin(lo, d);
            hi = std::fmax(hi, d);
            sq += d * d;
        }
        Stat s;
        s.bias = mean;
        s.peakToPeak = hi - lo;
        s.rms = std::sqrt(sq / double(v.size() - size_t(from)));
        return s;
    };
    *rawErr = summarize(raw, 30);   // 前 30 帧是拟合预热期，单列
    *clockErr = summarize(clk, 30);
    *drift = (frames - 1) * (realPeriodMs - nominalPeriodMs);
}

} // namespace

int main()
{
    int failures = 0;

    // ---- 1) 相机比标称快 0.5%（30.15fps）：5 秒采集 ----
    {
        Stat raw;
        Stat clk;
        double drift = 0.0;
        run(1000.0 / 30.15, 1000.0 / 30.00, 150, &raw, &clk, &drift);
        std::printf("[1] 150 帧 / 相机 30.15fps 而设备戳按 30.00 打：\n");
        std::printf("    裸到达时刻:  峰峰 %6.1f ms  RMS %5.1f ms\n", raw.peakToPeak, raw.rms);
        std::printf("    FrameClock:  峰峰 %6.1f ms  RMS %5.1f ms（理论累积漂移 %.1f ms）\n",
                    clk.peakToPeak, clk.rms, drift);
        // 判据：去均值后的峰峰值 < 8 ms（即 ±4 ms），远小于半个帧周期 16.7 ms
        if (clk.peakToPeak > 8.0 || clk.rms > 3.0) {
            std::printf("    FAIL: 帧间偏差应远小于半个帧周期（16.7 ms）\n");
            ++failures;
        }
    }

    // ---- 2) 相机与标称一致（理想 30fps），只剩到达抖动 ----
    {
        Stat raw;
        Stat clk;
        double drift = 0.0;
        run(1000.0 / 30.0, 1000.0 / 30.0, 300, &raw, &clk, &drift);
        std::printf("[2] 300 帧 / 理想 30fps，到达抖动 ±8 ms：\n");
        std::printf("    裸到达时刻:  峰峰 %6.1f ms  RMS %5.1f ms\n", raw.peakToPeak, raw.rms);
        std::printf("    FrameClock:  峰峰 %6.1f ms  RMS %5.1f ms\n", clk.peakToPeak, clk.rms);
        if (clk.peakToPeak > 8.0 || clk.rms > 3.0 || raw.rms < clk.rms * 2.0) {
            std::printf("    FAIL: 设备戳路径应基本消掉到达抖动\n");
            ++failures;
        }
    }

    // ---- 3) 后端不给设备时间戳（startTime = -1）→ 退回到达时刻且单调 ----
    {
        FrameClock clock;
        bool mono = true;
        std::int64_t prev = 0;
        for (int i = 0; i < 100; ++i) {
            const std::int64_t ts = clock.toWallMs(-1, 1000 + i * 33);
            if (ts <= prev) {
                mono = false;
            }
            prev = ts;
        }
        std::printf("[3] 无设备时间戳：%s（设备帧 %d / 到达帧 %d）\n",
                    mono ? "单调递增 OK" : "单调性 FAIL", clock.deviceFrames(),
                    clock.arrivalFrames());
        if (!mono || clock.usingDeviceClock()) {
            ++failures;
        }
    }

    // ---- 4) 流重启（设备时钟归零）不得产生倒退或二十秒的跳变 ----
    {
        FrameClock clock;
        for (int i = 0; i < 60; ++i) {
            clock.toWallMs(std::int64_t(i) * 33333, 5000 + i * 33);
        }
        const std::int64_t before = clock.toWallMs(60 * 33333, 5000 + 60 * 33);
        std::int64_t after = 0;
        for (int i = 0; i < 5; ++i) {
            after = clock.toWallMs(std::int64_t(i) * 33333, 5000 + 60 * 33 + 100 + i * 33);
        }
        std::printf("[4] 流重启：重启前 %lld，重启后 %lld（差 %lld ms，重置次数 %d）\n",
                    (long long)before, (long long)after, (long long)(after - before),
                    clock.clockResets());
        if (after < before || after - before > 1000) {
            std::printf("    FAIL: 重启后的时间戳应贴着到达时刻继续走\n");
            ++failures;
        }
    }

    std::printf("%s\n", failures == 0 ? "全部通过" : "存在失败项");
    return failures == 0 ? 0 : 1;
}
