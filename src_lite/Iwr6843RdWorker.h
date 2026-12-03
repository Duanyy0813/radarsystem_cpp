#pragma once

#include <QImage>
#include <QMutex>
#include <QObject>
#include <QQueue>

#include <complex>
#include <atomic>
#include <vector>

#include "Iwr6843Radar.h"
#include "SimpleFft.h"

// IWR6843 的 RD 谱（距离-多普勒功率图）。处理链：
//
//   1. 快时间（ADC 采样）维度加 Hann 窗
//   2. 快时间维 N 点 rangeFFT
//   3. 脉冲维均值 MTI：每个距离单元先减掉本 TX/RX 慢时间序列的复均值
//      （频域上等价于把零速 bin 置零，静止目标与静止杂波被抑制）
//   4. 脉冲（chirp）维度加 Hann 窗
//   5. 慢时间维 loops 点 dopplerFFT（与脉冲数一致，不补零）
//   6. 多普勒维 fftshift —— 零速移到中间行
//   7. 所有虚拟通道（numTx × numRx）的功率非相干累加
//
// 距离维 N 点 FFT（N = 采样数）、多普勒维 loops 点 FFT（loops = 脉冲数），
// 均不补零；注意与华为那条链路不同（那边距离维 128→256 补零）；但上屏配色改成与华为一致：线性功率 / 本帧最大功率，不是 dB 相对
// 中值。dB 仍算，只用于状态栏的峰值读数与 SNR 检出判定，不参与配色。
// 唯一的例外是标定模式（setDbScale）：以噪声中值为 0 dB 的 SNR 色标
// （0..+60 dB，仍是 jet）。
//
// 不做去直流、不置 guard、不做时域平滑。这些"看起来更干净"的操作都会改变
// RD 谱本身，读到的就不再是雷达这一帧的数据了。
class Iwr6843RdWorker : public QObject
{
    Q_OBJECT

public:
    explicit Iwr6843RdWorker(QObject *parent = nullptr);

public slots:
    void setParams(const Iwr6843Params &params);
    // 采集期间为 true：RD 谱图只是预览（ti.bin 落盘与它无关），上屏至少压到
    // 100 ms 一帧；退出采集立刻恢复原节奏。收包/落盘从头到尾不受影响。
    void setCaptureMode(bool on);
    // 标定模式：false 时跳过慢时间复均值（不做均值 MTI），角反/静止目标
    // 会留在零速行；只影响预览，ti.bin 始终是原始 ADC。
    void setMtiEnabled(bool on);
    // 标定模式配套：按 SNR 着色（仍用 jet）——10·log10(p / 全图噪声中值)，
    // 0..+60 dB 铺满色图。关 MTI 后 0.15 m 的静止泄漏比目标高 20~30 dB，
    // 若以本帧最大值为满量程，目标会被压暗到几乎看不见。
    void setDbScale(bool on);
    // gapFilled=true 表示这一帧的字节流里补过零（有丢包），相位已经不连续：
    // 直接不出图，界面保持上一帧，避免整幅谱突然换脸那种「跳变」。
    void enqueueFrame(const QByteArray &frame, qint64 tsMs, bool gapFilled = false);
    void processPending();

public:
    // 因为补过零被跳过的帧数（界面状态栏显示用）
    qint64 skippedGapFrames() const { return skippedGapFrames_.load(std::memory_order_relaxed); }

signals:
    // 与华为 RD 同向：横向 x = 距离 bin（宽 N），纵向 y = 速度行（高 loops），
    // 零速在中间行（第 loops/2 行）。RGB32。
    void rdImageReady(const QImage &image, qint64 frameTsMs);
    // 本帧最强的那个单元（距离像素 x、显示行 y）与相对噪声中值的 dB。
    // 不做任何区域排除：最强点在哪就报哪，零速行也不例外（MTI 之后零速行只剩
    // 残差，读数偏低是正常的，但那是真实算出来的值）。
    //
    // detected 只是「这个峰够不够算目标」：全图取最大值时，纯噪声也能比中值高
    // 13~14 dB，所以门槛放在这之上。
    void rdPeakReady(int x, int y, double db, bool detected, qint64 frameTsMs);

private:
    // 调用时必须持有 mutex_。
    int throttleIntervalMsLocked() const;
    QImage buildRd(const QByteArray &frame, int *peakX, int *peakY, double *peakDb,
                   bool *detected);

    QMutex mutex_;
    QQueue<QPair<QByteArray, qint64>> queue_;
    bool scheduled_ = false;

    Iwr6843Params params_;
    SimpleFft rangeFft_;
    SimpleFft dopplerFft_;
    std::vector<float> hannFast_;
    std::vector<float> hannSlow_;

    // 帧缓冲在 setParams() 里按当前波形一次分配、逐帧复用。笔记本上每帧
    // 786 KB cube + 131 KB power 的反复 new/delete 会明显放大卡顿，但数值不变。
    std::vector<std::complex<float>> cube_;
    std::vector<std::complex<float>> fftBuf_;
    std::vector<double> power_;
    std::vector<double> samples_;

    // 上屏限频（只作用于显示，不影响收包/落盘）。0 = 按单帧计算耗时自动决定：
    // 计算 ≤30 ms 不限帧；超过后按 2×耗时拉长间隔，最多降到 5 fps。
    // IWR_RD_MAX_FPS 可强制指定；IWR_RD_PROFILE=1 打印单帧计算耗时。
    int forcedMaxDisplayFps_ = 0;
    double computeMsEwma_ = 0.0;
    qint64 lastAcceptedTsMs_ = 0;
    // 采集期间强制 ≥100 ms 一图（预览专用；收包/落盘走别的线程，不受影响）
    bool captureMode_ = false;
    std::atomic<bool> mtiEnabled_{true};
    std::atomic<bool> dbScale_{false};

    // 上屏的 dB 直接取本帧实测值，不做任何时域滤波：画面/数值就是这一帧
    // 传感器读到的数据。想让画面稳，唯一正确的方向是把「读」做稳（不丢包、
    // 不补零），而不是把看起来抖动的数据抹平 —— 平滑会把真实变化也一起抹掉，
    // 静止目标与缓慢移动的目标分不出来。
    static constexpr int kMaxGapSkipStreak = 5;   // 连续跳过上限，超过就放一张
    int gapStreak_ = 0;
    std::atomic<qint64> skippedGapFrames_{0};

    // 「算目标」的信噪比下限（相对全图中值）。N×loops 个单元里取最大值，
    // 纯噪声就能到 13~14 dB 左右，所以门槛必须高过它。
    static constexpr double kDetectSnrDb = 16.0;
};
