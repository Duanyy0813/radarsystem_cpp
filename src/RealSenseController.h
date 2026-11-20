#pragma once

#include <QByteArray>
#include <QImage>
#include <QObject>
#include <QString>
#include <QThread>

#include <atomic>

#include "RealSenseApi.h"

// 深度 Z16 -> 伪彩 QImage。采集实时预览与采集文件夹回放共用这同一份实现，
// 保证同一原始数据在任何时候看到的颜色完全一致（固定 3 m 量程、无效 0 深灰，
// 不做逐帧自适应——自适应会让静止场景颜色随噪声跳动、且回放与采集观感不符）。
// z 为小端 uint16 行主序、共 w*h 个；scale 为米/1 LSB；centerDistanceOut 可为空。
QImage colorizeDepthPreview(const void *z, int w, int h, double scale,
                            double *centerDistanceOut = nullptr);

// 一个 frameset 拆出来的两路数据。RGB 与深度来自同一次 wait_for_frames，
// 各自带 SDK 给的时间戳（Windows 上就是 Unix 毫秒墙钟，可直接与雷达帧对齐）。
// 经排队连接跨线程投递，QImage/QByteArray 都是隐式共享，代价可忽略。
struct RealSenseFrame
{
    qint64 rgbTsMs = 0;
    qint64 depthTsMs = 0;
    // 彩色帧的两种形态，**有且只有一种非空**：
    //   rgbJpeg —— 相机自己编好的 MJPEG 字节流（USB 上压缩传输，省约 26 MB/s）。
    //              录制时原样进 AVI，不解码也不重编码；预览由转换线程解码一次。
    //   rgb     —— 解码后的 RGB888。只有在设备不支持 MJPEG、回退到 RGB8 时才非空。
    // 消费者统一按「先看 rgbJpeg、再看 rgb」的顺序取，两条路都能走。
    QByteArray rgbJpeg;
    QImage rgb;             // RGB888，原始采集分辨率（回退路径）
    QImage depthPreview;    // Z16 伪彩（仅供显示，不落盘）
    QByteArray depthZ16;    // uint16 小端、行主序、逐帧连续，w*h*2 字节（原始精度）
    int depthWidth = 0;
    int depthHeight = 0;
    double depthScale = RealSense::kDefaultDepthScale; // 米 / 1 LSB
    int timestampDomain = 0;
    double centerDistanceM = 0.0; // 画面中心区域的中位距离，状态栏用
    bool depthValid = false;

    bool hasColor() const { return !rgbJpeg.isEmpty() || !rgb.isNull(); }
};
Q_DECLARE_METATYPE(RealSenseFrame)

// 采集线程写、UI 读的诊断计数器。区分"相机没出帧"和"我们没跟上"全靠它：
// emitted 是 SDK 真正交付的 frameset 数，Controller 侧的 framesReceived 是
// 主线程处理完的帧数，两者之差就是排队长度。
struct RealSenseStats
{
    std::atomic<qint64> emitted{0};   // SDK 交付的 frameset 数
    std::atomic<int> staleDepth{0};   // 深度时间戳明显落后于 RGB 的帧数
};

// 采集工作对象：整段 SDK 生命周期都在独立线程里，包括 LoadLibrary、
// pipeline_start/wait_for_frames 与每一帧的像素拷贝。主线程只收结果。
// 这样 wait_for_frames 的阻塞和 30fps 的伪彩计算都不会卡 UI。
class RealSenseWorker : public QObject
{
    Q_OBJECT

public:
    explicit RealSenseWorker(std::atomic<bool> *stopFlag, RealSenseStats *stats,
                             std::atomic<bool> *recordDepth = nullptr,
                             QObject *parent = nullptr)
        : QObject(parent), stop_(stopFlag), stats_(stats), recordDepth_(recordDepth)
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
    // 实际生效的采集档位（与请求不同说明触发了自动降速）
    void profileChanged(const QString &text);
    // 相机标定 JSON（彩色/深度内参、深度单位、两路外参），每次打开只发一次
    void calibrationReady(const QString &json);

private:
    std::atomic<bool> *stop_;
    RealSenseStats *stats_;
    std::atomic<bool> *recordDepth_;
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
    // 相机实际支持的「彩色 + Z16 深度」同 (分辨率, 帧率) 档位，形如
    // "640x480@30"。SDK/设备不可用时返回空并写 note。
    static QStringList supportedProfiles(QString *note = nullptr);

    bool start(int width = 640, int height = 480, int fps = 30);
    void stop();
    bool isRunning() const;
    bool isClosing() const { return closing_; }

    // 本次会话是否要写深度原始帧（depth.raw）。false 时采集线程不再为每帧
    // 复制 614 KB 的 Z16（只做伪彩预览），直接省掉这部分 CPU 与内存带宽。
    void setRecordDepth(bool on) { recordDepth_.store(on, std::memory_order_relaxed); }

    QString deviceText() const { return deviceText_; }
    QString formatText() const { return formatText_; }
    // 本次打开的相机标定（JSON 文本，未收到时为空的）。采集目录里的
    // camera_info.json 就是这份内容，后续做姿态估计/点云反投影直接读它。
    QString calibrationJson() const { return calibrationJson_; }
    // 主线程已处理（上屏/入库）的帧数
    int framesReceived() const { return framesReceived_.load(std::memory_order_relaxed); }
    // 采集线程真正从 SDK 取到的帧数。远大于 framesReceived 说明主线程积压；
    // 两者都小说明相机自己没出帧（USB 带宽/降速）。
    qint64 framesEmitted() const { return stats_.emitted.load(std::memory_order_relaxed); }
    // 深度时间戳明显落后于 RGB 的帧数（同一次 frameset 里深度是旧的）
    int staleDepthFrames() const { return stats_.staleDepth.load(std::memory_order_relaxed); }
    // 相机协商到的 USB 代际（"2.1" / "3.2" …，空=未知）
    QString usbType() const { return usbType_; }
    // 是否因为 USB2 带宽不足自动降了帧率
    bool lowBandwidthMode() const { return lowBandwidth_; }

signals:
    void frameReady(const RealSenseFrame &frame);
    void errorOccurred(const QString &text);
    void info(const QString &text);
    // 实际生效的采集档位（自动降速后会与请求不同）
    void formatChanged(const QString &text);
    // 相机标定 JSON（彩色/深度内参、深度单位、两路外参），每次打开只发一次
    void calibrationReady(const QString &json);
    // 异步停止完成：pipeline_stop 实测约 3 s，stop() 不再阻塞 UI，
    // 通过本信号通知按钮可以重新打开。
    void stopped();

private:
    QThread thread_;
    RealSenseWorker *worker_ = nullptr;
    std::atomic<bool> stopRequested_{false};
    std::atomic<bool> recordDepth_{false};   // 采集线程读：是否复制 Z16
    std::atomic<int> framesReceived_{0};
    // stop() 已发出但线程还在 pipeline_stop 收尾；此窗口内禁止重新 start。
    bool closing_ = false;
    RealSenseStats stats_;
    QString deviceText_;
    QString formatText_;
    QString calibrationJson_;
    QString usbType_;
    bool lowBandwidth_ = false;
};
