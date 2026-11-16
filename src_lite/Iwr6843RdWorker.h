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

// IWR6843 的 RD 谱（距离-多普勒功率图），按交接文档 5.2–5.5 实现：
//
//   每 chirp/RX：Q 取反（硬件 Q 符号与上位机相反）→ 去均值(去直流) → Hann → N 点 FFT
//   每 TX/RX/距离单元：取 loops 个慢时间复值 → 复域减均值(MTI) → Hann → FFT
//   12 个虚拟通道累加功率 → 多普勒维插值到 128 → guard 6 → 噪声中值归一 → 0–20 dB
//
// 与华为那条链路的 RdWorker 不是一回事（那边 3072 chirp × 128 采样、按阵元做
// 相位补偿），所以单独一个 worker，两路可以同时跑。
class Iwr6843RdWorker : public QObject
{
    Q_OBJECT

public:
    explicit Iwr6843RdWorker(QObject *parent = nullptr);

public slots:
    void setParams(const Iwr6843Params &params);
    // 慢时间复域减均值（MTI）。开着 = 抑制零速（静止目标/静止杂波不出现在谱上），
    // 关掉 = 全谱显示，静止目标回到零速行，代价是强静止反射会吃满动态范围。
    void setMtiEnabled(bool on);
    // gapFilled=true 表示这一帧的字节流里补过零（有丢包），相位已经不连续：
    // 直接不出图，界面保持上一帧，避免整幅谱突然换脸那种「跳变」。
    void enqueueFrame(const QByteArray &frame, qint64 tsMs, bool gapFilled = false);
    void processPending();

public:
    // 因为补过零被跳过的帧数（界面状态栏显示用）
    qint64 skippedGapFrames() const { return skippedGapFrames_.load(std::memory_order_relaxed); }

signals:
    // 128（距离）× 128（多普勒）RGB32；零多普勒在中间行
    void rdImageReady(const QImage &image, qint64 frameTsMs);
    // 本帧最强的那个单元（距离像素 x、显示行 y）与相对噪声的 dB。
    // 不要从 RGB 反推峰值：jet 彩在高亮端会饱和，r+g+b 的最大值根本不在峰值处。
    //
    // detected 是「这个峰算不算目标」：MTI 的零速泄漏带（零速行左右各两行）里
    // 只可能是残留，不可能有真实目标；再加上噪声峰本身的量级（128×122 个单元
    // 取最大，比噪声中值高 13 dB 是常态），不过阈值的一律不认。
    void rdPeakReady(int x, int y, double db, bool detected, qint64 frameTsMs);

private:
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
    int dopplerBins_ = 128;

    // 上屏的 dB 直接取本帧实测值，不做任何时域滤波：画面/数值就是这一帧
    // 传感器读到的数据。想让画面稳，唯一正确的方向是把「读」做稳（不丢包、
    // 不补零），而不是把看起来抖动的数据抹平 —— 平滑会把真实变化也一起抹掉，
    // 静止目标与缓慢移动的目标分不出来。
    static constexpr int kMaxGapSkipStreak = 5;   // 连续跳过上限，超过就放一张
    int gapStreak_ = 0;
    std::atomic<qint64> skippedGapFrames_{0};

    // MTI 开关（主线程改、RD 线程读）
    std::atomic<bool> mtiEnabled_{true};

    // ---- 峰值判定 ----
    // MTI 的零速泄漏带：减均值等价于把 DC bin 置零，Hann 窗又把 DC 的能量摊到
    // 相邻 bin，所以零速附近这几行永远是残留最亮的地方，不是目标。
    // 单位是 64 点 FFT 的 bin；显示是 128 行，所以换算要乘 2。
    //
    // 取 3 是实测出来的：静止场景（15616 个单元）里，排除到 2 还会剩 19~22 dB
    // 的强杂波肩部（2.4 m 处那个 56 dB 静止反射的 MTI 残留），排除到 3 之后
    // 最大值回落到 13.6~14.4 dB —— 那就是纯噪声峰的量级了。代价是 |v| < 0.9 m/s
    // 的慢速目标看不见，但这本来就是 MTI 抑制的范围。
    static constexpr int kZeroLeakBins = 3;
    // 「算目标」的信噪比下限（相对全图中值）。128×122 个单元里取最大值，
    // 纯噪声就能到 13~14 dB 左右（实测 13.2~14.4），所以门槛必须高过它。
    static constexpr double kDetectSnrDb = 16.0;
    // 关掉 MTI 时零速行是真数据，不能排除，门槛也回到「有起伏就算」。
    static constexpr double kDetectSnrDbMtiOff = 6.0;
};
