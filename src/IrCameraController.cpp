#include "IrCameraController.h"

#include <QCoreApplication>
#include <QDateTime>
#include <QDir>
#include <QMutexLocker>

#include <algorithm>
#include <chrono>
#include <cstring>
#include <thread>
#include <vector>

// ---------------------------------------------------------------------------
// AGC：原始 A/D 量（偏置约 3600、动态约 100~150 counts）拉伸到 0..255。
// 行序自下而上 -> 显示要行倒序。伪彩三套：灰度 / 铁红 / jet。
// 用 1%/99% 百分位估计区间（隔点采样，回调线程不能做重活）。
//
// 左右方向随安装方向而定（SDK 手册 §6.1/§6.3）：现场这台需要 180°
// （行倒序 + 左右翻转）才与真实场景、RealSense 一致。默认开左右翻转，
// RADAR_IR_MIRROR=0 可关掉（只剩行倒序），换安装方向时无需重编译即可选。
// 这里只影响显示图；落盘的 infrared.raw 始终是 SDK 原始 int16，绝不改。
// ---------------------------------------------------------------------------
QImage IrCameraController::renderRaw(const QByteArray &raw, int w, int h, int palette)
{
    static const bool mirrorH = qgetenv("RADAR_IR_MIRROR") != "0";
    if (w <= 0 || h <= 0 || raw.size() < w * h * 2) {
        return QImage();
    }
    const short *src = reinterpret_cast<const short *>(raw.constData());
    const int n = w * h;

    std::vector<short> sample;
    sample.reserve(n / 4);
    for (int i = 0; i < n; i += 4) {
        sample.push_back(src[i]);
    }
    std::nth_element(sample.begin(), sample.begin() + sample.size() / 100, sample.end());
    const int lo = sample[sample.size() / 100];
    std::nth_element(sample.begin(), sample.begin() + sample.size() * 99 / 100, sample.end());
    int hi = sample[sample.size() * 99 / 100];
    if (hi <= lo) {
        hi = lo + 1;
    }

    QImage img(w, h, QImage::Format_RGB32);
    for (int y = 0; y < h; ++y) {
        const short *row = src + (h - 1 - y) * w;   // 行倒序：第 0 行是画面底部
        QRgb *dst = reinterpret_cast<QRgb *>(img.scanLine(y));
        for (int x = 0; x < w; ++x) {
            // mirrorH 时列也倒序：row[w-1-x] -> dst[x]，即整体旋转 180°
            const int srcX = mirrorH ? (w - 1 - x) : x;
            int v = (int(row[srcX]) - lo) * 255 / (hi - lo);
            v = std::max(0, std::min(255, v));
            int r = v, g = v, b = v;
            if (palette == 1) {          // ironbow（铁红）：黑->紫->红->黄->白
                if (v < 64)       { r = v * 2;           g = 0;                b = v * 4; }
                else if (v < 128) { r = 128 + (v-64)*2; g = 0;                b = 255 - (v-64)*4; }
                else if (v < 192) { r = 255;             g = (v-128)*4;        b = 0; }
                else              { r = 255;             g = 255;              b = (v-192)*4; }
            } else if (palette == 2) {   // jet：蓝->青->黄->红
                if (v < 64)       { r = 0;                g = 0;                b = 128 + v*2; }
                else if (v < 128) { r = 0;                g = (v-64)*4;         b = 255; }
                else if (v < 192) { r = (v-128)*4;        g = 255;              b = 255 - (v-128)*4; }
                else              { r = 255;             g = 255 - (v-192)*4;  b = 0; }
            }
            dst[x] = qRgb(std::max(0, std::min(255, r)),
                          std::max(0, std::min(255, g)),
                          std::max(0, std::min(255, b)));
        }
    }
    return img;
}

// ---------------------------------------------------------------------------
// IrCaptureWorker
// ---------------------------------------------------------------------------
std::atomic<IrCaptureWorker *> IrCaptureWorker::instance_{nullptr};

IrCaptureWorker::IrCaptureWorker(QObject *parent)
    : QObject(parent)
    , api_(ircam::sharedApi())
{
    instance_.store(this, std::memory_order_release);
}

IrCaptureWorker::~IrCaptureWorker()
{
    // 只摘回调桥；绝不在这里 exit/unload SDK —— 后台线程可能仍在跑，
    // FreeLibrary 会让残留回调跳到已卸载地址崩溃（dll_unloaded + 0xC0000005）。
    instance_.store(nullptr, std::memory_order_release);
}

int __stdcall IrCaptureWorker::onFrame(ircam::FrameData *f)
{
    IrCaptureWorker *self = instance_.load(std::memory_order_acquire);
    if (!self || !f || !f->frameSrcData || f->frameSrcDataLength <= 0) {
        return 0;
    }
    self->framesSeen.fetch_add(1, std::memory_order_relaxed);
    const int w = f->frameWidth;
    const int h = f->frameHeight;
    const int len = f->frameSrcDataLength * 2;   // 元素数 -> 字节数

    QMutexLocker lock(&self->frameMutex_);
    self->pending_.tsMs = QDateTime::currentMSecsSinceEpoch();  // 回调到达即打戳
    self->pending_.width = w;
    self->pending_.height = h;
    self->pending_.raw = QByteArray(reinterpret_cast<const char *>(f->frameSrcData), len);
    self->hasPending_ = true;
    return 0;   // 伪彩在 run() 里做，回调里只拷贝，绝不阻塞 SDK 线程
}

int __stdcall IrCaptureWorker::onStatus(int s)
{
    IrCaptureWorker *self = instance_.load(std::memory_order_acquire);
    if (self) {
        emit self->statusChanged(
            s == ircam::DeviceConnectOk
                ? QStringLiteral("[红外] 设备已连接，开始出流")
                : QStringLiteral("[红外] 设备断开（status=%1）").arg(s));
    }
    return 0;
}

int __stdcall IrCaptureWorker::onSerial(ircam::SerialData *)
{
    return 0;   // 命令回包忽略（我们只需要出图）
}

void IrCaptureWorker::run()
{
    const QString appDir = QCoreApplication::applicationDirPath();
    const std::wstring wdir = appDir.toStdWString();
    const std::wstring dll = ircam::findLibrary(wdir);
    if (dll.empty()) {
        emit errorOccurred(QStringLiteral(
            "[红外] 找不到 GuideUSB2LiveStream.dll（可设 RADAR_IR_DLL 指定）"));
        emit statusChanged(QStringLiteral("__IR_STOPPED__"));
        return;
    }
    if (!ircam::devicePresent()) {
        emit errorOccurred(QStringLiteral(
            "[红外] 未检测到 Mars 热像模组（USB VID_04B4&PID_F7F7）；请检查驱动与连接"));
        emit statusChanged(QStringLiteral("__IR_STOPPED__"));
        return;
    }
    if (!api_.load(dll)) {
        emit errorOccurred(QStringLiteral("[红外] SDK 加载失败：%1")
                               .arg(QString::fromStdWString(dll)));
        emit statusChanged(QStringLiteral("__IR_STOPPED__"));
        return;
    }
    // 会话每轮走完整周期（手册 §4）：initial ... closestream -> exit。
    // DLL 进程级常驻、绝不 FreeLibrary —— 那才是 dll_unloaded 闪退的根源；
    // exit 与 FreeLibrary 是两件事，不能为了避崩把 exit 一起删掉。
    // 只 initial 一次且关闭不 exit，会导致同进程第二次 openstream 失败。
    if (api_.initial() <= 0) {
        emit errorOccurred(QStringLiteral("[红外] guide_usb_initial 失败"));
        emit statusChanged(QStringLiteral("__IR_STOPPED__"));
        return;
    }
    bool sessionOpen = true;
    auto closeSession = [&]() {
        if (!sessionOpen) {
            return;
        }
        sessionOpen = false;
        api_.closestream();
        QThread::msleep(500);   // 等 SDK 帧线程收尾
        api_.exit();
        QThread::msleep(300);   // 等 exit 后的残留回调收尾
        // exit 后 SDK 线程可能仍在回调；先摘桥，让在途回调安全直接返回
        detachCallbacks();
    };

    // 必须先注册 serial 回调，否则 sendcommand 没有回包
    api_.getserialdata(1, onSerial);
    api_.sendcommand(reinterpret_cast<char *>(const_cast<unsigned char *>(ircam::kCmdShutter)), 12);
    QThread::msleep(200);
    api_.sendcommand(reinterpret_cast<char *>(const_cast<unsigned char *>(ircam::kCmdRaw)), 12);
    QThread::msleep(200);
    api_.sendcommand(reinterpret_cast<char *>(const_cast<unsigned char *>(ircam::kCmdQuery)), 12);
    QThread::msleep(200);

    ircam::DeviceInfo devInfo = {256, 192, ircam::GuideRaw};
    const int r = api_.openstream(&devInfo, onFrame, onStatus);
    if (r != 0) {
        emit errorOccurred(QStringLiteral("[红外] openstream 失败（返回 %1）").arg(r));
        closeSession();   // 已 initial，失败也要走完周期，否则下次仍起不来
        emit statusChanged(QStringLiteral("__IR_STOPPED__"));
        return;
    }
    api_.sendcommand(reinterpret_cast<char *>(const_cast<unsigned char *>(ircam::kCmdQuery)), 12);
    emit info(QStringLiteral("[红外] 已开流：256×192 RAW，DLL %1")
                  .arg(QString::fromStdWString(dll)));

    // 限流转发：30 fps 一次，只取最新帧。stop 时退出循环。
    while (!stopRequested.load(std::memory_order_acquire)) {
        IrFrame frame;
        {
            QMutexLocker lock(&frameMutex_);
            if (hasPending_) {
                frame = pending_;
                hasPending_ = false;
            }
        }
        // 会话长驻：即使「关闭红外」也继续消费 SDK 回调（取帧后丢弃），
        // 否则 SDK 内部缓冲堆积、状态异常。只在 forwarding 时渲染/转发。
        if (!frame.raw.isEmpty() && forwarding.load(std::memory_order_acquire)) {
            // 采集线程里做 AGC + 伪彩（隔点百分位 + 逐像素查表，256×192 很快）
            frame.image = IrCameraController::renderRaw(frame.raw, frame.width, frame.height, 1);
            emit frameReady(frame);
        }
        QThread::msleep(33);
    }

    // 到这里说明整个程序在退出（shutdown 置了 stopRequested），才真正关会话。
    // 运行期间的「关闭红外」不会走到这里 —— 真机 SDK 关流后不可恢复，
    // 必须让流长驻，关闭只停转发。
    closeSession();
    emit statusChanged(QStringLiteral("__IR_STOPPED__"));
}

// ---------------------------------------------------------------------------
// IrCameraController
// ---------------------------------------------------------------------------
IrCameraController::IrCameraController(QObject *parent)
    : QObject(parent)
{
    qRegisterMetaType<IrFrame>("IrFrame");
}

IrCameraController::~IrCameraController()
{
    disconnect(this, nullptr, nullptr, nullptr);
    shutdown();
}

bool IrCameraController::sdkAvailable()
{
    static bool cached = false;
    static bool probed = false;
    if (!probed) {
        const std::wstring dll = ircam::findLibrary(QCoreApplication::applicationDirPath().toStdWString());
        cached = !dll.empty();
        probed = true;
    }
    return cached;
}

QString IrCameraController::sdkStatusText()
{
    const std::wstring dll = ircam::findLibrary(QCoreApplication::applicationDirPath().toStdWString());
    return dll.empty() ? QStringLiteral("红外 SDK 未找到（GuideUSB2LiveStream.dll）")
                       : QStringLiteral("红外 SDK: %1").arg(QString::fromStdWString(dll));
}

QString IrCameraController::libraryPath()
{
    return QString::fromStdWString(
        ircam::findLibrary(QCoreApplication::applicationDirPath().toStdWString()));
}

bool IrCameraController::devicePresent()
{
    return ircam::devicePresent();
}

qint64 IrCameraController::framesEmitted() const
{
    return worker_ ? worker_->framesSeen.load(std::memory_order_relaxed) : 0;
}

bool IrCameraController::start()
{
    // 会话已经在跑：只恢复帧转发，绝不再次 initial/openstream。
    // 真机实测该 SDK 每进程只能 initial 一次，且 closestream 后无法恢复，
    // 重建会话只会导致「关一次后就开不了」。
    if (worker_ && thread_.isRunning()) {
        forwarding_.store(true, std::memory_order_release);
        worker_->forwarding.store(true, std::memory_order_release);
        return true;
    }
    // 上次启动失败遗留的 worker（线程已结束）先清掉
    if (worker_) {
        worker_->detachCallbacks();
        delete worker_;
        worker_ = nullptr;
    }

    forwarding_.store(true, std::memory_order_release);
    running_.store(true, std::memory_order_release);
    worker_ = new IrCaptureWorker();
    worker_->forwarding.store(true, std::memory_order_release);
    worker_->moveToThread(&thread_);

    IrCaptureWorker *w = worker_;
    connect(&thread_, &QThread::started, w, [w]() { w->run(); });
    connect(w, &IrCaptureWorker::frameReady, this, &IrCameraController::frameReady);
    connect(w, &IrCaptureWorker::errorOccurred, this, &IrCameraController::errorOccurred);
    connect(w, &IrCaptureWorker::info, this, &IrCameraController::info);
    connect(w, &IrCaptureWorker::statusChanged, this, [this](const QString &text) {
        if (text == QStringLiteral("__IR_STOPPED__")) {
            forwarding_.store(false, std::memory_order_release);
            running_.store(false, std::memory_order_release);
            thread_.quit();
        } else {
            emit info(text);
        }
    });
    thread_.start(QThread::HighPriority);
    return true;
}

void IrCameraController::stop()
{
    // 逻辑关闭：停止向 UI/采集转发并让调用方清空画面；SDK 会话保持长驻，
    // 线程继续消费回调（取帧即弃），这样「再打开」可以立刻恢复出图。
    forwarding_.store(false, std::memory_order_release);
    if (worker_) {
        worker_->forwarding.store(false, std::memory_order_release);
    }
}

void IrCameraController::shutdown()
{
    forwarding_.store(false, std::memory_order_release);
    if (worker_) {
        worker_->forwarding.store(false, std::memory_order_release);
    }
    if (!thread_.isRunning()) {
        if (worker_) {
            worker_->detachCallbacks();
            delete worker_;
            worker_ = nullptr;
        }
        return;
    }
    if (worker_) {
        worker_->stopRequested.store(true, std::memory_order_release);
    }
    // 收尾要 closestream 500ms + exit 300ms + 循环 33ms，给 2500 ms 上限
    thread_.quit();
    if (!thread_.wait(2500)) {
        emit errorOccurred(QStringLiteral("[红外] 采集线程未在 2500 ms 内退出，继续等待"));
        // 不能把 worker_ 置空后让 QThread 继续跑：析构运行中的 QThread 会
        // 直接 abort 进程。再等一轮，仍不退才强制终止（只在进程退出路径）。
        if (!thread_.wait(3000)) {
            thread_.terminate();
            thread_.wait(1000);
        }
    }
    if (!thread_.isRunning() && worker_) {
        // 先摘掉回调桥并留出在途回调的退出窗口，再删 worker，防止 UAF。
        worker_->detachCallbacks();
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
        delete worker_;
        worker_ = nullptr;
    }
    running_.store(false, std::memory_order_release);
}
