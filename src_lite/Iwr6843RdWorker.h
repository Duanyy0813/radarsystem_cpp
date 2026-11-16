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
    void rdPeakReady(int x, int y, double db, qint64 frameTsMs);

private:
    QImage buildRd(const QByteArray &frame, int *peakX, int *peakY, double *peakDb);

    QMutex mutex_;
    QQueue<QPair<QByteArray, qint64>> queue_;
    bool scheduled_ = false;

    Iwr6843Params params_;
    SimpleFft rangeFft_;
    SimpleFft dopplerFft_;
    std::vector<float> hannFast_;
    std::vector<float> hannSlow_;
    int dopplerBins_ = 128;

    // 显示用的时域平滑（只作用于上屏的 dB，不动峰值判定与落盘数据）。
    // 噪声底每帧会抖 ±1 dB 左右，加上 12 个通道累加后散斑逐帧随机，
    // 不平滑时静场看起来像在「跳」；20 fps 下 2~3 帧的等效时间常数
    // 既压住散斑，又不影响看人走动。
    std::vector<float> dbSmooth_;
    bool smoothValid_ = false;
    static constexpr int kMaxGapSkipStreak = 5;   // 连续跳过上限，超过就放一张
    int gapStreak_ = 0;
    std::atomic<qint64> skippedGapFrames_{0};
};
