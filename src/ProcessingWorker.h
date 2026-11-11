#pragma once

#include <QObject>
#include <QImage>
#include <QMutex>
#include <QQueue>
#include <complex>
#include <vector>

#include "PointCloudTypes.h"
#include "RadarParser.h"

class QTimer;

class ProcessingWorker : public QObject
{
    Q_OBJECT

public:
    // CFAR 检测器类型。Os 为二维有序统计 OS-CFAR（默认），Ca 为单元平均 CA-CFAR，
    // 保留 CA 仅用于对比调参。
    enum class CfarMethod
    {
        Os,
        Ca
    };

    struct FastCfarConfig
    {
        int guardDoppler = 3;   // 多普勒向保护单元数
        int guardRange = 3;     // 距离向保护单元数
        int trainDoppler = 5;   // 多普勒向单侧训练单元数
        int trainRange = 5;     // 距离向单侧训练单元数
        int rankIndex = -1;     // 显式指定阶次 k（1 起算），<0 表示由 rankRatio 推导
        double rankRatio = 0.75; // k = round(rankRatio * N)，OS-CFAR 典型取 3/4 抗多目标
        double alpha = 0.0;     // >0 时直接作为门限系数，覆盖 Pfa 推导值
        double pfa = 1e-4;      // 目标虚警概率，用于反解门限系数
        double minTrainRatio = 0.5; // 边界处有效训练单元占比下限，低于该值不做检测
        bool perQuadrant = false;   // true: 四个子窗分别取 OS 后取最大（OSGO 抗遮蔽）
        CfarMethod method = CfarMethod::Os;
    };

    explicit ProcessingWorker(QObject *parent = nullptr);

    // 预建 FFT 计划。FFTW 的 planner 不是线程安全的，而且「建计划」不能与
    // 「执行计划」并发；多线程处理启动后再建计划就可能崩（堆损坏/崩在
    // libfftw3-3.dll）。主线程应在起 worker 之前调用，把用到的长度都预热好，
    // 运行期就只剩 fftw_execute_dft，没有 planner 活动。
    static void warmUpFft(int length);

public slots:
    void enqueueFrame(const RadarFrame &frame);
    void processPending();
    // CFAR / 点云总开关（主线程经队列连接设置，与本对象同线程串行执行，
    // 所以 cfarEnabled_ 不需要加锁）。
    // false 时只跑到 RD 谱图：距离 FFT + 多普勒 FFT + 功率累加照旧，
    // 跳过 CFAR 二维检测、跳过 dopplerCube 的拷贝、跳过 DOA 空间谱搜索，
    // 也不发 pointCloudReady。这是低配机上真正省时间的开关。
    void setCfarEnabled(bool enabled);

signals:
    // 只发 RD 谱图：2D 点云图早已由 3D 视图取代（pointCloudReady 直连），
    // 原先每帧还要画一张 640x640 的抗锯齿图并跨线程传 1.6 MB，纯属浪费。
    void frameProcessed(int chirpCount, const QImage &rdImage, qint64 frameTimestampMs);
    void pointCloudReady(const PointCloudFrame &frame);

private:
    QImage buildRdImage(
        const RadarFrame &frame,
        std::vector<uint8_t> *outDetect = nullptr,
        std::vector<std::complex<double>> *outDopplerCube = nullptr,
        std::vector<double> *outRdNorm = nullptr) const;
    // detect 允许为空（CFAR 关闭时没有检测结果），此时只画谱图不着色标红。
    QImage renderRdImage(
        const std::vector<double> &rdNorm,
        const std::vector<uint8_t> &detect,
        int dopplerBins,
        int rangeBins) const;
    // 对每个检测单元做 DOA 空间谱搜索，输出点云与「被采用」的检测图。
    // 不再顺带渲染 2D 俯视图：那张图只服务过早期 2D 显示，现在是纯开销。
    void buildPointCloud(
        const std::vector<uint8_t> &detect,
        const std::vector<std::complex<double>> &dopplerCube,
        int dopplerBins,
        int rangeBins,
        int virtualRx,
        PointCloudFrame *outPointCloud,
        std::vector<uint8_t> *outSelectedDetect) const;
    
    QMutex mutex_;
    QQueue<RadarFrame> frameQueue_;
    FastCfarConfig fastCfarConfig_;
    bool processScheduled_ = false;
    bool cfarEnabled_ = true;

    void init_steering();
    FastCfarConfig loadFastCfarConfig() const;
    std::vector<std::complex<double>> steering;
    // 共轭导引矢量，float 交错存储 (re, im)：空间谱搜索内层用
    std::vector<float> steeringF;

};
