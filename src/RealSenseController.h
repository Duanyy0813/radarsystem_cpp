#pragma once

#include <QByteArray>
#include <QImage>
#include <QObject>
#include <QString>
#include <QThread>

#include <atomic>

#include "RealSenseApi.h"

// 一个 frameset 拆出来的两路数据。RGB 与深度来自同一次 wait_for_frames，
// 各自带 SDK 给的时间戳（Windows 上就是 Unix 毫秒墙钟，可直接与雷达帧对齐）。
// 经排队连接跨线程投递，QImage/QByteArray 都是隐式共享，代价可忽略。
struct RealSenseFrame
{
    qint64 rgbTsMs = 0;
    qint64 depthTsMs = 0;
    QImage rgb;             // RGB888，原始采集分辨率
    QImage depthPreview;    // Z16 伪彩（仅供显示，不落盘）
    QByteArray depthZ16;    // uint16 小端，行主序，w*h*2 字节（原始精度）
    int depthWidth = 0;
    int depthHeight = 0;
    double depthScale = RealSense::kDefaultDepthScale; // 米 / 1 LSB
    int timestampDomain = 0;
    double centerDistanceM = 0.0; // 画面中心区域的中位距离，状态栏用
    bool depthValid = false;
};
Q_DECLARE_METATYPE(RealSenseFrame)

// 采集工作对象：整段 SDK 生命周期都在独立线程里，包括 LoadLibrary、
// pipeline_start/wait_for_frames 与每一帧的像素拷贝。主线程只收结果。
// 这样 wait_for_frames 的阻塞和 30fps 的伪彩计算都不会卡 UI。
class RealSenseWorker : public QObject
{
    Q_OBJECT

public:
    explicit RealSenseWorker(std::atomic<bool> *stopFlag, QObject *parent = nullptr)
        : QObject(parent), stop_(stopFlag)
    {
    }

public slots:
    // 由 QThread::started 触发；内部阻塞循环，直到 stop 标志置起。
    void run(int width, int height, int fps, const QString &appDir);

signals:
    void frameReady(const RealSenseFrame &frame);
    void info(const QString &text);
    void errorOccurred(const QString &text);
    void stopped();

private:
    std::atomic<bool> *stop_;
};

// 供 UI 用的门面。start() 之前先调 sdkAvailable() 判断能不能列进下拉框。
class RealSenseController : public QObject
{
    Q_OBJECT

public:
    explicit RealSenseController(QObject *parent = nullptr);
    ~RealSenseController() override;

    // 探测 SDK（结果缓存，热插拔 DLL 不改变判断）。不含设备是否在线。
    static bool sdkAvailable();
    static QString sdkStatusText();
    static QString libraryPath();

    bool start(int width = 640, int height = 480, int fps = 30);
    void stop();
    bool isRunning() const;

    QString deviceText() const { return deviceText_; }
    QString formatText() const { return formatText_; }
    int framesReceived() const { return framesReceived_.load(std::memory_order_relaxed); }

signals:
    void frameReady(const RealSenseFrame &frame);
    void errorOccurred(const QString &text);
    void info(const QString &text);

private:
    QThread thread_;
    RealSenseWorker *worker_ = nullptr;
    std::atomic<bool> stopRequested_{false};
    std::atomic<int> framesReceived_{0};
    QString deviceText_;
    QString formatText_;
};
