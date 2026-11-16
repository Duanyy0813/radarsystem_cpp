#pragma once

#include <cmath>
#include <complex>
#include <vector>

// 定长 radix-2 复数 FFT（就地，非线程安全）。
//
// 为什么不直接用 FFTW：IWR6843 这条链路里要用 FFT 的地方有两处——采集线程里
// 做一次性的「流起点对齐」（128 点，要试 128 个偏移）和 RD 处理线程（128 点
// 快时间 + 64 点慢时间）。两处都在各自的线程里跑，而 FFTW 的 planner 既不是
// 线程安全的，也不能和 execute 并发；沿用现有 RdWorker 那套「主线程预建计划、
// 采集前 warmUp」的做法，就得让两个模块的生命周期互相牵制。
//
// 这里的点数都很小（128 / 64），手写 radix-2 的耗时完全可以忽略：
// 每帧约 768 次 128 点 + 1536 次 64 点 ≈ 3 MFLOP，20 fps 下占用不到 60 MFLOP/s。
// 换来的是每个线程各自持有一份计划，互不干扰、也没有跨模块初始化顺序问题。
class SimpleFft
{
public:
    explicit SimpleFft(int n = 0) { reset(n); }

    // n 必须是 2 的幂；传 0 表示未初始化，forward() 什么都不做
    void reset(int n)
    {
        n_ = n;
        log2n_ = 0;
        while ((1 << log2n_) < n_) {
            ++log2n_;
        }
        tw_.resize(n_ > 0 ? n_ / 2 : 0);
        for (int k = 0; k < n_ / 2; ++k) {
            const double ang = -2.0 * M_PI * double(k) / double(n_);
            tw_[k] = std::complex<float>(float(std::cos(ang)), float(std::sin(ang)));
        }
        rev_.resize(n_);
        for (int i = 0; i < n_; ++i) {
            int r = 0;
            for (int b = 0; b < log2n_; ++b) {
                r = (r << 1) | ((i >> b) & 1);
            }
            rev_[i] = r;
        }
    }

    int size() const { return n_; }
    bool valid() const { return n_ > 0; }

    // 原地正变换（不归一化）。要求 data 至少有 size() 个元素。
    void forward(std::complex<float> *data) const
    {
        if (n_ <= 1) {
            return;
        }
        for (int i = 0; i < n_; ++i) {
            const int j = rev_[i];
            if (j > i) {
                const std::complex<float> t = data[i];
                data[i] = data[j];
                data[j] = t;
            }
        }
        for (int len = 2; len <= n_; len <<= 1) {
            const int half = len >> 1;
            const int step = n_ / len;
            for (int i = 0; i < n_; i += len) {
                int k = 0;
                for (int j = 0; j < half; ++j, k += step) {
                    const std::complex<float> u = data[i + j];
                    const std::complex<float> v = data[i + j + half] * tw_[k];
                    data[i + j] = u + v;
                    data[i + j + half] = u - v;
                }
            }
        }
    }

private:
    int n_ = 0;
    int log2n_ = 0;
    std::vector<std::complex<float>> tw_;
    std::vector<int> rev_;
};
