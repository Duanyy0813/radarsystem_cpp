#pragma once

#include <QImage>
#include <QElapsedTimer>
#include <QMutex>
#include <QObject>
#include <QQueue>

#include <atomic>

#include "RadarParser.h"

// 精简版处理线程：只算 RD 谱图（距离-多普勒功率图），到此为止。
//
// 与完整版的差别不只是删掉 CFAR / DOA / 点云，还顺带砍掉两处原本只为点云
// 服务、对 RD 谱没有任何贡献的计算：
//   1. 每帧 262144 次 sin/cos —— 多普勒 FFT 后按发射阵元做的相位补偿。
//      补偿因子模为 1，乘不乘都不改变 |X|²，而 RD 谱只累加功率，所以结果
//      逐位相同（点云版需要复相位才能做 DOA，才不得不算）。
//   2. 24x128x128 的多普勒立方体（6.3 MB/帧）：点云版要把它传给测角环节，
//      这里没人要，连分配都省了。
//
// 另外两点是通道上的优化：
//   * range FFT 直接在 FFTW 的输入缓冲里加窗，省掉「填 vector → 拷进缓冲 →
//     结果再拷回 vector」这两次往返（3072 个 chirp × 128 个采样点）。
//   * 归一化与 Jet 着色合成一遍，直接写 QImage 的 scanLine，不再产出
//     中间那份 16384 个 double 的归一化数组。
class RdWorker : public QObject
{
    Q_OBJECT

public:
    explicit RdWorker(QObject *parent = nullptr);

    // 预建 FFT 计划。FFTW 的 planner 不是线程安全的，也不能与 execute 并发，
    // 必须由主线程在启动 worker 之前完成（与完整版同一套约束）。
    static void warmUpFft(int length);

public slots:
    void enqueueFrame(const RadarFrame &frame);
    void processPending();
    // 断开串口/切换数据源时清空还没处理的帧，避免清屏后残留帧又把旧谱图画回来
    void clear();
    // 采集期间为 true：队列里积压的帧一帧都不丢（数据完整性优先）。
    // 平时为 false：只保留最新一帧，处理慢时自动丢旧帧，界面永远不会滞后。
    void setKeepAllFrames(bool on);
    // 标定模式：false 时不减慢时间复均值（不做均值 MTI），静止目标/角反
    // 会留在零速行；只影响预览，huawei.dat 里始终是原始整帧字节。
    void setMtiEnabled(bool on);
    // 标定模式配套：RD 谱改按 SNR 着色（仍用 jet）——10·log10(p / 全图噪声
    // 中值)，0 dB..+60 dB 铺满色图。关 MTI 后静止泄漏比目标高 20~30 dB，按本帧
    // 最大值归一的话目标几乎全黑；以噪声为基准才看得清角反。
    void setDbScale(bool on);

signals:
    // rdImage 为 64x128 的 RGB32 谱图（距离 64 × 多普勒 128，显示端自行缩放）；
    // frameTimestampMs 是该帧完整到达串口时的墙钟时刻，用于和视频对齐。
    // chirpCount/sampleCount 原样带出，采集索引要记这两个值。
    void frameProcessed(const QImage &rdImage, qint64 frameTimestampMs,
                        int chirpCount, int sampleCount);

private:
    QImage buildRd(const RadarFrame &frame) const;

    QMutex mutex_;
    QQueue<RadarFrame> queue_;
    bool scheduled_ = false;
    bool keepAll_ = false;
    std::atomic<bool> mtiEnabled_{true};
    std::atomic<bool> dbScale_{false};

    // RD 预览节拍（只在 processPending 里读写）：采集期间按间隔出图，
    // 但每一帧仍照常投递，保证对齐/落盘不缺帧。
    QElapsedTimer lastPreview_;
    bool lastPreviewValid_ = false;
    bool previewInCapture_ = false;
};
