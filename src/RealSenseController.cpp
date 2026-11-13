#include "RealSenseController.h"

#include <QCoreApplication>
#include <QDateTime>

#include <algorithm>
#include <cmath>
#include <cstring>
#include <string>
#include <vector>

namespace {

// 深度伪彩查找表：近 → 蓝/青，远 → 黄/红；0（无效/无回波）给深灰。
// 固定量程 3 m 而不是逐帧自适应：自适应会让静止场景的颜色随噪声跳动。
constexpr double kColorMaxDistanceM = 3.0;

struct DepthLut
{
    QRgb c[256];
};

const DepthLut &depthLut()
{
    static const DepthLut lut = []() {
        DepthLut l{};
        for (int i = 0; i < 256; ++i) {
            const double t = double(i) / 255.0;
            double r = 0.0, g = 0.0, b = 0.0;
            if (t < 0.25) {
                r = 0.0; g = 4.0 * t; b = 1.0;
            } else if (t < 0.5) {
                r = 0.0; g = 1.0; b = 1.0 - 4.0 * (t - 0.25);
            } else if (t < 0.75) {
                r = 4.0 * (t - 0.5); g = 1.0; b = 0.0;
            } else {
                r = 1.0; g = 1.0 - 4.0 * (t - 0.75); b = 0.0;
            }
            l.c[i] = qRgb(int(r * 255.0 + 0.5), int(g * 255.0 + 0.5),
                          int(b * 255.0 + 0.5));
        }
        return l;
    }();
    return lut;
}

QImage colorizeDepth(const std::uint16_t *z, int w, int h, double scale,
                     double *centerDistanceOut)
{
    QImage img(w, h, QImage::Format_RGB32);
    if (img.isNull()) {
        return img;
    }
    const DepthLut &lut = depthLut();
    const QRgb invalid = qRgb(20, 20, 24);

    double centerSum = 0.0;
    int centerCount = 0;
    const int cy0 = h / 2 - 8, cy1 = h / 2 + 8;
    const int cx0 = w / 2 - 8, cx1 = w / 2 + 8;

    for (int y = 0; y < h; ++y) {
        QRgb *line = reinterpret_cast<QRgb *>(img.scanLine(y));
        const std::uint16_t *src = z + std::int64_t(y) * w;
        for (int x = 0; x < w; ++x) {
            const std::uint16_t v = src[x];
            if (v == 0) {
                line[x] = invalid;
                continue;
            }
            const double meters = double(v) * scale;
            int idx = int(meters / kColorMaxDistanceM * 255.0);
            idx = std::clamp(idx, 0, 255);
            line[x] = lut.c[idx];
            if (y >= cy0 && y < cy1 && x >= cx0 && x < cx1) {
                centerSum += meters;
                ++centerCount;
            }
        }
    }
    if (centerDistanceOut) {
        *centerDistanceOut = centerCount > 0 ? centerSum / centerCount : 0.0;
    }
    return img;
}

} // namespace

// ---------------------------------------------------------------------------
// Worker
// ---------------------------------------------------------------------------

void RealSenseWorker::run(int width, int height, int fps, const QString &appDir)
{
    qRegisterMetaType<RealSenseFrame>("RealSenseFrame");

    RealSense::Api api;
    std::string loadErr;
    if (!api.load(appDir.toStdWString(), &loadErr)) {
        emit errorOccurred(QStringLiteral("RealSense SDK 不可用：%1")
                               .arg(QString::fromStdString(loadErr)));
        emit stopped();
        return;
    }
    emit info(QStringLiteral("[RealSense] SDK: %1")
                  .arg(QString::fromStdString(RealSense::narrow(api.libraryPath))));

    void *err = nullptr;
    auto clearErr = [&]() { api.clear(err); };

    void *ctx = api.create_context(RealSense::kApiVersion, &err);
    if (!ctx || err) {
        emit errorOccurred(QStringLiteral("RealSense 创建 context 失败：%1")
                               .arg(QString::fromStdString(api.message(err))));
        clearErr();
        api.unload();
        emit stopped();
        return;
    }

    // 设备信息只取一次，用于状态栏与日志（序列号便于多机时区分）
    void *list = api.query_devices(ctx, &err);
    const int devCount = list ? api.get_device_count(list, &err) : 0;
    clearErr();
    if (devCount <= 0) {
        emit errorOccurred(QStringLiteral("没有检测到 RealSense 设备"));
        if (list) {
            api.delete_device_list(list);
        }
        api.delete_context(ctx);
        api.unload();
        emit stopped();
        return;
    }
    void *dev0 = api.create_device(list, 0, &err);
    clearErr();
    if (dev0) {
        const char *name = api.get_device_info(dev0, RealSense::InfoName, &err);
        clearErr();
        const char *sn = api.get_device_info(dev0, RealSense::InfoSerial, &err);
        clearErr();
        const char *fw = api.get_device_info(dev0, RealSense::InfoFirmware, &err);
        clearErr();
        emit info(QStringLiteral("[RealSense] 设备 %1  序列号 %2  固件 %3")
                      .arg(QString::fromUtf8(name ? name : "?"),
                           QString::fromUtf8(sn ? sn : "?"),
                           QString::fromUtf8(fw ? fw : "?")));
        api.delete_device(dev0);
    }
    api.delete_device_list(list);

    void *cfg = api.create_config(&err);
    clearErr();
    api.config_enable_stream(cfg, RealSense::StreamDepth, -1, width, height,
                             RealSense::FormatZ16, fps, &err);
    clearErr();
    api.config_enable_stream(cfg, RealSense::StreamColor, -1, width, height,
                             RealSense::FormatRGB8, fps, &err);
    clearErr();
    void *pipe = api.create_pipeline(ctx, &err);
    clearErr();
    void *profile = api.pipeline_start_with_config(pipe, cfg, &err);
    if (!profile || err) {
        emit errorOccurred(QStringLiteral("RealSense 启动双流失败：%1")
                               .arg(QString::fromStdString(api.message(err))));
        clearErr();
        if (profile) {
            api.delete_pipeline_profile(profile);
        }
        api.delete_pipeline(pipe);
        api.delete_config(cfg);
        api.delete_context(ctx);
        api.unload();
        emit stopped();
        return;
    }
    clearErr();

    // 深度单位（米/LSB）从设备读，不从 D4xx 默认 0.001 硬猜
    double depthScale = RealSense::kDefaultDepthScale;
    void *profDev = api.pipeline_profile_get_device(profile, &err);
    clearErr();
    if (profDev) {
        void *sensors = api.query_sensors(profDev, &err);
        const int n = sensors ? api.get_sensors_count(sensors, &err) : 0;
        clearErr();
        for (int i = 0; i < n; ++i) {
            void *s = api.create_sensor(sensors, i, &err);
            clearErr();
            if (!s) {
                continue;
            }
            const int isDepth = api.is_sensor_extendable_to(
                s, RealSense::ExtensionDepthSensor, &err);
            clearErr();
            if (isDepth) {
                const float scale = api.get_depth_scale(s, &err);
                clearErr();
                if (scale > 0.0f) {
                    depthScale = double(scale);
                }
            }
            api.delete_sensor(s);
        }
        if (sensors) {
            api.delete_sensor_list(sensors);
        }
        api.delete_device(profDev);
    }
    emit info(QStringLiteral("[RealSense] 双流 %1x%2@%3  RGB8 + Z16，"
                             "深度标定 %4 m/LSB，帧时间戳=墙钟")
                  .arg(width).arg(height).arg(fps)
                  .arg(depthScale, 0, 'g', 6));

    int timeouts = 0;
    int incomplete = 0;
    while (!stop_->load(std::memory_order_relaxed)) {
        err = nullptr;
        void *frameset = api.pipeline_wait_for_frames(pipe, 1000, &err);
        if (!frameset || err) {
            clearErr();
            if (frameset) {
                api.release_frame(frameset);
            }
            // 1 s 超时是停止判据的一部分，正常预览也会偶尔撞上；连续 10 次
            // （约 10 s）没有帧才说明设备真的断了。
            if (++timeouts == 10) {
                emit errorOccurred(QStringLiteral("RealSense 连续 10 秒没有出帧"));
            }
            continue;
        }
        timeouts = 0;

        err = nullptr;
        const int count = api.embedded_frames_count(frameset, &err);
        clearErr();

        const void *colorData = nullptr;
        const void *depthData = nullptr;
        int colorBytes = 0, depthBytes = 0;
        int colorW = 0, colorH = 0, depthW = 0, depthH = 0;
        double colorTs = 0.0, depthTs = 0.0;
        int domain = -1;
        std::vector<void *> subframes;
        subframes.reserve(std::max(0, count));

        for (int i = 0; i < count; ++i) {
            err = nullptr;
            void *f = api.extract_frame(frameset, i, &err);
            clearErr();
            if (!f) {
                continue;
            }
            subframes.push_back(f);
            int stream = 0, format = 0, index = 0, uid = 0, streamFps = 0;
            int w = 0, h = 0;
            err = nullptr;
            const void *sp = api.get_frame_stream_profile(f, &err);
            clearErr();
            err = nullptr;
            api.get_stream_profile_data(sp, &stream, &format, &index, &uid,
                                        &streamFps, &err);
            clearErr();
            err = nullptr;
            api.get_video_stream_resolution(sp, &w, &h, &err);
            clearErr();
            err = nullptr;
            const double ts = api.get_frame_timestamp(f, &err);
            clearErr();
            err = nullptr;
            const int dm = api.get_frame_timestamp_domain(f, &err);
            clearErr();
            err = nullptr;
            const int bytes = api.get_frame_data_size(f, &err);
            clearErr();
            err = nullptr;
            const void *data = api.get_frame_data(f, &err);
            clearErr();

            if (domain < 0) {
                domain = dm;
            }
            if (stream == RealSense::StreamColor
                && format == RealSense::FormatRGB8 && data
                && bytes >= w * h * 3 && !colorData) {
                colorData = data;
                colorBytes = bytes;
                colorW = w;
                colorH = h;
                colorTs = ts;
            } else if (stream == RealSense::StreamDepth
                       && format == RealSense::FormatZ16 && data
                       && bytes >= w * h * 2 && !depthData) {
                depthData = data;
                depthBytes = bytes;
                depthW = w;
                depthH = h;
                depthTs = ts;
            }
        }

        // 两路都必须到齐才发：RGB 帧号是 camera.avi 的帧号，深度序列按这个
        // 帧号对齐，缺一路会让后面所有行错开一格。
        if (colorData && depthData) {
            RealSenseFrame out;
            out.depthWidth = depthW;
            out.depthHeight = depthH;
            out.depthScale = depthScale;
            out.timestampDomain = domain;
            // SDK 的时间戳是 OS 墙钟（Unix ms）。个别固件可能退回硬件时钟，
            // 那时数值会远小于 1e12，退回应用侧到达时刻，避免把 0 附近的
            // 数字当时间戳写进 csv。
            const qint64 arrival = QDateTime::currentMSecsSinceEpoch();
            out.rgbTsMs = colorTs > 1.0e12 ? qint64(colorTs + 0.5) : arrival;
            out.depthTsMs = depthTs > 1.0e12 ? qint64(depthTs + 0.5) : arrival;

            QImage rgb(colorW, colorH, QImage::Format_RGB888);
            if (!rgb.isNull()) {
                for (int y = 0; y < colorH; ++y) {
                    std::memcpy(rgb.scanLine(y),
                                static_cast<const unsigned char *>(colorData)
                                    + std::int64_t(y) * colorW * 3,
                                std::size_t(colorW) * 3);
                }
                out.rgb = rgb;
            }
            out.depthZ16 = QByteArray(
                static_cast<const char *>(depthData),
                qsizetype(std::int64_t(depthW) * depthH * 2));
            out.depthPreview = colorizeDepth(
                reinterpret_cast<const std::uint16_t *>(out.depthZ16.constData()),
                depthW, depthH, depthScale, &out.centerDistanceM);
            out.depthValid = !out.depthZ16.isEmpty() && !out.depthPreview.isNull();
            if (!out.rgb.isNull() && out.depthValid) {
                emit frameReady(out);
            }
        } else if (++incomplete <= 3) {
            emit info(QStringLiteral("[RealSense] 第 %1 组帧缺一路（RGB=%2 深度=%3），已跳过")
                          .arg(incomplete)
                          .arg(colorData ? QStringLiteral("有") : QStringLiteral("无"),
                               depthData ? QStringLiteral("有") : QStringLiteral("无")));
        }

        for (void *f : subframes) {
            api.release_frame(f);
        }
        api.release_frame(frameset);
    }

    api.pipeline_stop(pipe, &err);
    clearErr();
    api.delete_pipeline_profile(profile);
    api.delete_pipeline(pipe);
    api.delete_config(cfg);
    api.delete_context(ctx);
    api.unload();
    emit stopped();
}

// ---------------------------------------------------------------------------
// Controller
// ---------------------------------------------------------------------------

namespace {
bool &sdkAvailableCache()
{
    static bool cached = false;
    return cached;
}
QString &sdkStatusCache()
{
    static QString text;
    return text;
}
} // namespace

bool RealSenseController::sdkAvailable()
{
    if (!sdkStatusCache().isEmpty()) {
        return sdkAvailableCache();
    }
    RealSense::Api api;
    std::string err;
    // 探测时用 exe 所在目录（发布包 bin/ 可能自带 DLL）
    const std::wstring appDir =
        QCoreApplication::applicationDirPath().toStdWString();
    const bool ok = api.load(appDir, &err);
    sdkAvailableCache() = ok;
    sdkStatusCache() = ok
        ? QStringLiteral("SDK 就绪（%1）")
              .arg(QString::fromStdString(RealSense::narrow(api.libraryPath)))
        : QStringLiteral("未检测到 SDK：%1").arg(QString::fromStdString(err));
    api.unload();
    return ok;
}

QString RealSenseController::sdkStatusText()
{
    if (sdkStatusCache().isEmpty()) {
        (void)sdkAvailable();
    }
    return sdkStatusCache();
}

QString RealSenseController::libraryPath()
{
    if (sdkStatusCache().isEmpty()) {
        (void)sdkAvailable();
    }
    RealSense::Api api;
    std::string err;
    QString path;
    if (api.load(QCoreApplication::applicationDirPath().toStdWString(), &err)) {
        path = QString::fromStdString(RealSense::narrow(api.libraryPath));
        api.unload();
    }
    return path;
}

RealSenseController::RealSenseController(QObject *parent)
    : QObject(parent)
{
    qRegisterMetaType<RealSenseFrame>("RealSenseFrame");
}

RealSenseController::~RealSenseController()
{
    stop();
}

bool RealSenseController::start(int width, int height, int fps)
{
    stop();
    if (!sdkAvailable()) {
        emit errorOccurred(sdkStatusText());
        return false;
    }

    stopRequested_.store(false, std::memory_order_relaxed);
    framesReceived_.store(0, std::memory_order_relaxed);
    worker_ = new RealSenseWorker(&stopRequested_);
    worker_->moveToThread(&thread_);

    RealSenseWorker *w = worker_;
    const QString appDir = QCoreApplication::applicationDirPath();
    // QThread::started 在 worker 所在的线程里派发这个 lambda；捕获指针副本，
    // 不从 this 再取一次，避免与 stop() 里的置空发生竞争。
    connect(&thread_, &QThread::started, w,
            [w, width, height, fps, appDir]() {
                w->run(width, height, fps, appDir);
            });
    connect(w, &RealSenseWorker::frameReady, this,
            [this](const RealSenseFrame &f) {
                framesReceived_.fetch_add(1, std::memory_order_relaxed);
                emit frameReady(f);
            });
    connect(w, &RealSenseWorker::info, this,
            [this](const QString &text) {
                if (text.startsWith(QStringLiteral("[RealSense] 设备"))) {
                    deviceText_ = text.mid(QStringLiteral("[RealSense] 设备 ").size());
                }
                emit info(text);
            });
    connect(w, &RealSenseWorker::errorOccurred, this,
            &RealSenseController::errorOccurred);
    // SDK 加载失败 / 设备掉线时 run() 会提前返回；不 quit 的话线程会一直挂着
    // 空事件循环，isRunning() 也永远是 true。
    connect(w, &RealSenseWorker::stopped, &thread_, &QThread::quit);

    formatText_ = QStringLiteral("RealSense RGB8 %1x%2@%3 + Z16 深度")
                      .arg(width).arg(height).arg(fps);
    thread_.start(QThread::HighPriority);
    return true;
}

void RealSenseController::stop()
{
    if (!thread_.isRunning()) {
        delete worker_;
        worker_ = nullptr;
        formatText_.clear();
        deviceText_.clear();
        return;
    }
    stopRequested_.store(true, std::memory_order_relaxed);
    // 必须先 quit 再 wait：run() 是跑在线程事件循环里的槽，quit 会在它这次
    // 返回后结束事件循环；反过来会白等满 3 s。wait_for_frames 有 1 s 超时，
    // 所以正常 1 s 内就能收干净。
    thread_.quit();
    if (!thread_.wait(3000)) {
        emit errorOccurred(QStringLiteral("RealSense 采集线程未在 3 秒内退出"));
        // 线程还在跑时不能删它的对象；宁可留一个待回收对象，也不能 UAF。
        worker_ = nullptr;
        formatText_.clear();
        deviceText_.clear();
        return;
    }
    // 线程已停，deleteLater 不会再被派发，直接删。
    delete worker_;
    worker_ = nullptr;
    formatText_.clear();
    deviceText_.clear();
}

bool RealSenseController::isRunning() const
{
    return thread_.isRunning();
}
