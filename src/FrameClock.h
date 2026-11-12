#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <deque>
#include <vector>

// 摄像头帧的时钟换算：把「设备时间戳」还原成与雷达同源的墙钟毫秒。
//
// 为什么需要它：
//   原来每帧时间戳取的是"这帧到达 Qt 回调时的墙钟"（QDateTime::currentMSecsSinceEpoch）。
//   那一刻包含 USB 传输、驱动缓冲、Windows 调度等一整套抖动，实测相邻帧到达
//   时刻相对理想 33.3 ms 网格的残差标准差约 12 ms、极值近 40 ms。于是"最近邻
//   匹配最坏偏差 = 半个摄像头帧周期（30fps ≈ 17 ms）"这个理论值根本不成立，
//   落盘数据里能出现 20~25 ms 的对齐偏差。
//
//   Qt 的 WMF 后端其实已经给了帧自己的时间戳：QVideoFrame::startTime()，
//   直接来自 Media Foundation 的 IMFSample（100ns 单位，见 qwindowsmediadevicereader.cpp
//   的 frame.setStartTime(llTimestamp * 0.1)）。它是"帧被驱动产出的时刻"，
//   不受应用侧排队影响，天然均匀。
//
// 做两件事：
//   1. 用最近若干帧的 (设备时刻, 到达时刻) 做最小二乘拟合，得到
//      wall = base + slope * dev。slope 修掉设备时钟与墙钟的速率差
//      （不能只减一个固定偏移：相机按 30.15fps 跑而 WMF 按 30.00 打戳时，
//      5 秒下来会累积二十多毫秒的系统性漂移）。
//   2. 截距用「残差 25 分位」而不是均值：均值会被偶发的传输卡顿拖高，
//      25 分位贴近"最快送达那一类帧"，也就是设备产出后最短的传输延迟。
//      这是个常数偏置（所有帧一样），不影响帧间相对关系，但能把整体偏移压到最小。
//
// 设备时间戳缺失（Qt 里是 -1）或明显异常时自动退回到达时刻，保证任何后端都能跑。
// 输出保证单调递增，因为上层缓冲按时间升序做二分查找。
class FrameClock
{
public:
    void reset()
    {
        window_.clear();
        haveFit_ = false;
        slope_ = 1.0;
        baseMs_ = 0.0;
        lastDevUs_ = -1;
        lastTsMs_ = 0;
        devFrames_ = 0;
        arrivalFrames_ = 0;
        resets_ = 0;
    }

    // devUs：QVideoFrame::startTime()（微秒，无效为 -1 或 0）
    // arrivalMs：帧到达应用侧时的墙钟毫秒（兜底用）
    std::int64_t toWallMs(std::int64_t devUs, std::int64_t arrivalMs)
    {
        if (devUs <= 0) {
            ++arrivalFrames_;
            return monotonic(arrivalMs);
        }

        // 设备时钟回退或跳变（重新打开流、驱动复位、切格式）→ 之前的拟合作废。
        // 阈值取 3 s：正常掉帧不会超过它，而流重启一定会。
        if (lastDevUs_ > 0 && (devUs < lastDevUs_ || devUs - lastDevUs_ > 3'000'000)) {
            window_.clear();
            haveFit_ = false;
            ++resets_;
        }
        lastDevUs_ = devUs;
        ++devFrames_;

        const double devMs = double(devUs) / 1000.0;
        window_.push_back({devMs, double(arrivalMs)});
        if (window_.size() > kWindow) {
            window_.pop_front();
        }
        // 头几帧没有拟合条件，每帧都重算；稳定后每 kRefitEvery 帧重算一次，
        // 滑窗本身是逐帧推进的，没必要每帧都做最小二乘
        if (devFrames_ < int(kSettleSamples) || !haveFit_ || (devFrames_ % kRefitEvery) == 1) {
            refit();
        }

        const double wall = baseMs_ + slope_ * devMs;
        return monotonic(std::int64_t(wall >= 0.0 ? wall + 0.5 : wall - 0.5));
    }

    // 诊断：设备时钟相对墙钟的速率偏差（ppm，正=设备走得更快）
    double rateErrorPpm() const { return (slope_ - 1.0) * 1.0e6; }
    // 诊断：当前的设备时刻→墙钟截距（ms）
    double baseMs() const { return baseMs_; }
    bool usingDeviceClock() const { return devFrames_ >= arrivalFrames_; }
    int deviceFrames() const { return devFrames_; }
    int arrivalFrames() const { return arrivalFrames_; }
    int clockResets() const { return resets_; }

private:
    struct Sample
    {
        double devMs = 0.0;
        double arrivalMs = 0.0;
    };

    void refit()
    {
        const int n = int(window_.size());
        if (n < 3) {
            // 样本太少：先按"本帧到达时刻 - 设备时刻"瞬时对齐，别让前几帧没有时间戳
            if (n > 0) {
                const Sample &last = window_.back();
                slope_ = 1.0;
                baseMs_ = last.arrivalMs - last.devMs;
            }
            return;
        }

        double meanDev = 0.0;
        double meanArr = 0.0;
        for (const Sample &s : window_) {
            meanDev += s.devMs;
            meanArr += s.arrivalMs;
        }
        meanDev /= n;
        meanArr /= n;

        double sxx = 0.0;
        double sxy = 0.0;
        for (const Sample &s : window_) {
            const double d = s.devMs - meanDev;
            sxx += d * d;
            sxy += d * (s.arrivalMs - meanArr);
        }

        double slope = (sxx > 0.0) ? (sxy / sxx) : 1.0;

        // 斜率的显著性检验。90 帧 ≈ 3 s 的窗口上，到达抖动（实测 σ≈5 ms）
        // 会让斜率估计本身有约 ±500 ppm 的随机误差；直接拿去用，5 秒采集的
        // 尾部就会被这团噪声推偏七八毫秒 —— 比抖动本身还糟。所以：
        // 只有当 |slope-1| 超过 3σ 时才认为"设备时钟与墙钟真的不同步"，
        // 否则老实按 1.0 走（此时用不着斜率，误差只剩截距的估计误差）。
        std::vector<double> resid;
        resid.reserve(size_t(n));
        for (const Sample &s : window_) {
            resid.push_back(s.arrivalMs - slope * s.devMs);
        }
        const size_t mid = size_t(resid.size() / 2);
        std::nth_element(resid.begin(), resid.begin() + mid, resid.end());
        const double medResid = resid[mid];

        std::vector<double> dev;
        dev.reserve(size_t(n));
        for (double r : resid) {
            dev.push_back(std::fabs(r - medResid));
        }
        std::nth_element(dev.begin(), dev.begin() + mid, dev.end());
        const double sigma = 1.4826 * dev[mid];      // 稳健标准差（MAD）
        const double sigmaSlope = (sxx > 0.0) ? sigma / std::sqrt(sxx) : 1.0;

        if (!(slope > 0.99 && slope < 1.01) || std::fabs(slope - 1.0) < 3.0 * sigmaSlope) {
            slope = 1.0;
        }
        // 斜率也要限速：从 1.0 一步跳到 0.995，会让"窗口边缘那一帧"瞬间平移
        // 七八毫秒（斜率差 × 半窗时长），时间轴上就是一个台阶。每次最多 200 ppm，
        // 真实速率差（几百到几千 ppm）半秒内就跟上了。
        if (!haveFit_) {
            slope_ = slope;
        } else {
            const double dSlope = slope - slope_;
            slope_ += std::max(-kMaxSlopeStep, std::min(kMaxSlopeStep, dSlope));
        }

        // 截距用残差中位数：对偶发的传输卡顿稳健，又不会像"滑动最小值"那样
        // 随着样本变多一路往下爬（那样整条时间轴会慢慢往前漂）。
        // 注意必须按最终采用的 slope_ 重算：斜率被显著性检验退回 1.0 时，
        // 上面那组残差还带着噪声斜率的倾斜，直接拿它的中位数当截距，
        // 时间轴会跟着斜率噪声一路跑偏（实测能漂十几毫秒）。
        for (size_t i = 0; i < resid.size(); ++i) {
            resid[i] = window_[i].arrivalMs - slope_ * window_[i].devMs;
        }
        std::nth_element(resid.begin(), resid.begin() + mid, resid.end());
        const double target = resid[mid];

        if (window_.size() >= kSettleSamples) {
            // 样本够了，中位数估计已经稳到 1 ms 级，直接对齐；
            // 每 10 帧最大的修正量也就一两毫秒，看不出来
            baseMs_ = target;
            haveFit_ = true;
            return;
        }
        // 预热期（头 30 帧 ≈ 1 s）还没有可靠估计，截距只能按"本帧到达时刻"
        // 临时给。一次跳到位会让视频时间轴在前几帧出现十几毫秒的断层，
        // 所以这段每帧重算一次、每次最多走 1 ms —— 8 ms 的初始误差
        // 在一秒内平滑收敛，肉眼和数值上都看不出来。
        const double step = target - baseMs_;
        baseMs_ += std::max(-kMaxBaseStepMs, std::min(kMaxBaseStepMs, step));
        haveFit_ = true;
    }

    std::int64_t monotonic(std::int64_t ts)
    {
        if (ts <= lastTsMs_) {
            ts = lastTsMs_ + 1; // 缓冲要求严格升序，宁可差 1 ms
        }
        lastTsMs_ = ts;
        return ts;
    }

    static constexpr size_t kWindow = 90;   // 90 帧 ≈ 30fps 下 3 s
    static constexpr int kRefitEvery = 10;  // 每 10 帧重拟合一次
    static constexpr size_t kSettleSamples = 30;  // 中位数可信所需的最小样本数
    static constexpr double kMaxBaseStepMs = 1.0; // 预热期单次重拟合最多修正的截距
    static constexpr double kMaxSlopeStep = 2.0e-4; // 单次重拟合最多修正的斜率（200 ppm）

    std::deque<Sample> window_;
    bool haveFit_ = false;
    double slope_ = 1.0;
    double baseMs_ = 0.0;
    std::int64_t lastDevUs_ = -1;
    std::int64_t lastTsMs_ = 0;
    int devFrames_ = 0;
    int arrivalFrames_ = 0;
    int resets_ = 0;
};
