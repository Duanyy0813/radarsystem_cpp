#pragma once

#include <QByteArray>
#include <QImage>
#include <QMutex>
#include <QObject>
#include <QThread>

#include <atomic>
#include <cstdint>

#include "IrCameraApi.h"

// 红外热像一帧：原始 int16 小端（256*192 元素）+ 采集墙钟 + 伪彩图。
// raw 是 SDK frame_src_data 的逐字节拷贝（偏置约 3600 的 A/D 量，不是温度）。
struct IrFrame
{
    qint64 tsMs = 0;
    int width = 0;
    int height = 0;
    QByteArray raw;    // int16 小端、行主序，w*h*2 字节
    QImage image;      // 行倒序 + AGC 灰度/伪彩后的显示图
};

// SDK 回调线程里的 worker（run() 阻塞在采集，帧只保留最新一帧）。
class IrCaptureWorker : public QObject
{
    Q_OBJECT
public:
    explicit IrCaptureWorker(QObject *parent = nullptr);
    ~IrCaptureWorker() override;

public slots:
    void run();

signals:
    void frameReady(const IrFrame &frame);
    void statusChanged(const QString &text);
    void errorOccurred(const QString &text);

signals:
    void info(const QString &text);

public:
    std::atomic<bool> stopRequested{false};
    // 是否把帧转发给 UI / 采集。真机 SDK 每进程只能 initial 一次、关流后不可恢复，
    // 所以「关闭红外」只停转发、不关 SDK 会话；这个标志就是按钮的开关语义。
    std::atomic<bool> forwarding{false};
    std::atomic<qint64> framesSeen{0};   // 回调收到的总帧数（诊断用）
    // 析构前先摘掉回调桥，给在途 SDK 回调留出退出窗口，避免回调线程
    // 访问正在析构的 worker（即使不再卸载 DLL，也要防这个 UAF）。
    void detachCallbacks() { instance_.store(nullptr, std::memory_order_release); }

private:
    static int __stdcall onFrame(ircam::FrameData *f);
    static int __stdcall onStatus(int s);
    static int __stdcall onSerial(ircam::SerialData *s);

    // 回调线程 -> worker 的桥：原子指针（SDK 回调线程与 UI 线程并发访问）
    static std::atomic<IrCaptureWorker *> instance_;

    // 指向进程级单例：DLL/会话常驻，stop 时不卸载（见 IrCameraApi.h）
    ircam::Api &api_;

    // 回调线程写、run() 读：只保留最新一帧，mutex 保护
    QMutex frameMutex_;
    IrFrame pending_;
    bool hasPending_ = false;
};

// 供 UI 用的门面。start() 之前先调 sdkAvailable()/devicePresent() 判断能否用。
class IrCameraController : public QObject
{
    Q_OBJECT
public:
    explicit IrCameraController(QObject *parent = nullptr);
    ~IrCameraController() override;

    // SDK 探测（结果缓存）。不含设备是否在线。
    static bool sdkAvailable();
    static QString sdkStatusText();
    static QString libraryPath();
    // 设备在线（SetupAPI 枚举硬件 ID，不调 SDK）
    static bool devicePresent();

    bool start();
    void stop();
    // 「红外是否开着」= 是否在转发帧；SDK 会话本身在进程内长驻。
    bool isRunning() const { return forwarding_.load(std::memory_order_acquire); }
    // 采集线程真正收到的帧数
    qint64 framesEmitted() const;
    // 伪彩/灰度：0=灰度 1=铁红 2=jet（默认铁红）
    void setPalette(int p) { palette_.store(p, std::memory_order_relaxed); }
    int palette() const { return palette_.load(std::memory_order_relaxed); }

    // 最近一次 Raw 帧的静态图生成（自测导出/缩略图也用）
    static QImage renderRaw(const QByteArray &raw, int w, int h, int palette);

signals:
    void frameReady(const IrFrame &frame);
    void errorOccurred(const QString &text);
    void info(const QString &text);

private:
    // 真正的线程/会话收尾，只在程序退出（析构）时调用一次。
    void shutdown();

    QThread thread_;
    IrCaptureWorker *worker_ = nullptr;
    std::atomic<bool> running_{false};      // 采集线程是否还活着（内部状态）
    std::atomic<bool> forwarding_{false};   // 是否转发帧（UI 开关语义）
    std::atomic<int> palette_{1};   // 0=gray 1=ironbow 2=jet
};

Q_DECLARE_METATYPE(IrFrame)
