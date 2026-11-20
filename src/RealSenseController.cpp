#include "RealSenseController.h"

#include <QCoreApplication>
#include <QDateTime>
#include <QDebug>
#include <QElapsedTimer>
#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonObject>
#include <QStringList>

#include <algorithm>
#include <cmath>
#include <cstring>
#include <string>
#include <vector>

namespace {

// 深度伪彩查找表：近 → 蓝/青，远 → 黄/红；0（无效/无回波）给深灰。
// 固定量程 3 m 而不是逐帧自适应：自适应会让静止场景的颜色随噪声跳动。
constexpr double kColorMaxDistanceM = 3.0;

// 同一 frameset 里深度与 RGB 的时间戳差超过这个值，就认为深度是上一轮的旧帧。
// 正常同刻出帧只有 ±1 ms；深度流被带宽挤停时差值会一路涨到几十秒。
constexpr double kMaxDepthSkewMs = 500.0;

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

// 16 位深度值 -> 颜色 的查表。逐像素做 double 除法 + clamp 是 640x480 上
// 最贵的一步（每帧 30 万次），而深度值只有 65536 种，全部预先算好即可：
// 每像素退化成一次查表 + 一次写。scale 恒定（0.001），只在换设备时重建。
const std::vector<QRgb> &depthColorTable(double scale)
{
    static std::vector<QRgb> table;
    static double cachedScale = -1.0;
    if (cachedScale == scale && !table.empty()) {
        return table;
    }
    const DepthLut &lut = depthLut();
    table.resize(65536);
    table[0] = qRgb(20, 20, 24); // 0 = 无回波/无效
    for (int v = 1; v < 65536; ++v) {
        const double meters = double(v) * scale;
        int idx = int(meters / kColorMaxDistanceM * 255.0);
        idx = std::clamp(idx, 0, 255);
        table[std::size_t(v)] = lut.c[idx];
    }
    cachedScale = scale;
    return table;
}

QImage colorizeDepth(const std::uint16_t *z, int w, int h, double scale,
                     double *centerDistanceOut)
{
    QImage img(w, h, QImage::Format_RGB32);
    if (img.isNull()) {
        return img;
    }
    const std::vector<QRgb> &table = depthColorTable(scale);
    for (int y = 0; y < h; ++y) {
        QRgb *line = reinterpret_cast<QRgb *>(img.scanLine(y));
        const std::uint16_t *src = z + std::int64_t(y) * w;
        for (int x = 0; x < w; ++x) {
            line[x] = table[src[x]];
        }
    }

    // 中心 16x16 的平均距离：只遍历这一小块，不再给每个像素加范围判断
    if (centerDistanceOut) {
        const int cy0 = std::max(0, h / 2 - 8);
        const int cy1 = std::min(h, h / 2 + 8);
        const int cx0 = std::max(0, w / 2 - 8);
        const int cx1 = std::min(w, w / 2 + 8);
        double sum = 0.0;
        int count = 0;
        for (int y = cy0; y < cy1; ++y) {
            const std::uint16_t *src = z + std::int64_t(y) * w;
            for (int x = cx0; x < cx1; ++x) {
                if (src[x] != 0) {
                    sum += double(src[x]) * scale;
                    ++count;
                }
            }
        }
        *centerDistanceOut = count > 0 ? sum / count : 0.0;
    }
    return img;
}

// rs2_distortion -> 可读名字。数值与 rs_types.h 一致（2.59.1）。
QString distortionName(int model)
{
    switch (model) {
    case 0: return QStringLiteral("none");
    case 1: return QStringLiteral("modified_brown_conrady");
    case 2: return QStringLiteral("inverse_brown_conrady");
    case 3: return QStringLiteral("brown_conrady");
    case 4: return QStringLiteral("fisheye");
    case 5: return QStringLiteral("brown_conrady_k6");
    default: return QStringLiteral("unknown");
    }
}

QJsonObject intrinsicsJson(const RealSense::Intrinsics &in)
{
    QJsonObject o;
    o[QStringLiteral("fx")] = double(in.fx);
    o[QStringLiteral("fy")] = double(in.fy);
    o[QStringLiteral("ppx")] = double(in.ppx);
    o[QStringLiteral("ppy")] = double(in.ppy);
    o[QStringLiteral("model")] = distortionName(in.model);
    o[QStringLiteral("modelId")] = in.model;
    QJsonArray coeffs;
    for (float c : in.coeffs) {
        coeffs.append(double(c));
    }
    o[QStringLiteral("coeffs")] = coeffs;
    return o;
}

QJsonObject extrinsicsJson(const RealSense::Extrinsics &e)
{
    QJsonObject o;
    QJsonArray r;
    for (float v : e.rotation) {
        r.append(double(v));
    }
    QJsonArray t;
    for (float v : e.translation) {
        t.append(double(v));
    }
    o[QStringLiteral("rotation")] = r;
    o[QStringLiteral("translation")] = t;
    return o;
}

} // namespace

// 公开入口：采集预览（本文件 run()）与回放模块（CaptureReplay）共用同一实现，
// 保证同一帧 Z16 在采集和回放下逐像素同色。
QImage colorizeDepthPreview(const void *z, int w, int h, double scale,
                            double *centerDistanceOut)
{
    return colorizeDepth(static_cast<const std::uint16_t *>(z), w, h, scale,
                         centerDistanceOut);
}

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
    bool usb2 = false;
    QString usbTypeText;
    QString deviceName;
    QString deviceSerial;
    QString deviceFirmware;
    // 彩色传感器实际支持的 MJPEG 档位。空 = 设备根本不支持 MJPEG。
    QStringList colorMjpegFps;  // 当前请求分辨率下可用的帧率
    QStringList colorMjpegAll;  // 全部 MJPEG 档，仅用于诊断输出
    QStringList colorFmtSeen;   // 彩色传感器实际给出的格式（诊断"枚举是否工作"）
    int colorProfileCount = 0;
    bool colorRgb15 = false;    // 当前分辨率是否有 RGB8/BGR8 15fps 档
    bool depth15 = false;       // 当前分辨率是否有 Z16 15fps 档
    if (dev0) {
        const char *name = api.get_device_info(dev0, RealSense::InfoName, &err);
        clearErr();
        const char *sn = api.get_device_info(dev0, RealSense::InfoSerial, &err);
        clearErr();
        const char *fw = api.get_device_info(dev0, RealSense::InfoFirmware, &err);
        clearErr();
        const char *usb = api.get_device_info(dev0, RealSense::InfoUsbType, &err);
        clearErr();
        usbTypeText = QString::fromLatin1(usb ? usb : "");
        deviceName = QString::fromUtf8(name ? name : "?");
        deviceSerial = QString::fromUtf8(sn ? sn : "?");
        deviceFirmware = QString::fromUtf8(fw ? fw : "?");
        usb2 = usbTypeText.startsWith(QLatin1Char('2'));
        emit info(QStringLiteral("[RealSense] 设备 %1  序列号 %2  固件 %3  USB %4")
                      .arg(QString::fromUtf8(name ? name : "?"),
                           QString::fromUtf8(sn ? sn : "?"),
                           QString::fromUtf8(fw ? fw : "?"),
                           usbTypeText.isEmpty() ? QStringLiteral("?") : usbTypeText));

        // 问设备「彩色到底能以哪些 (分辨率, 帧率, 格式) 出流」。
        // 这是决定 MJPEG 能不能用的唯一可靠依据：config_enable_stream
        // 是"记录式"的，请求不存在的组合也不会当场报错。
        void *sensors = api.query_sensors(dev0, &err);
        const int sensorCount = sensors ? api.get_sensors_count(sensors, &err) : 0;
        clearErr();
        for (int i = 0; i < sensorCount; ++i) {
            void *sensor = api.create_sensor(sensors, i, &err);
            clearErr();
            if (!sensor) {
                continue;
            }
            void *plist = api.get_stream_profiles(sensor, &err);
            clearErr();
            const int pcount = plist ? api.get_stream_profiles_count(plist, &err) : 0;
            clearErr();
            for (int k = 0; k < pcount; ++k) {
                const void *p = api.get_stream_profile(plist, k, &err);
                clearErr();
                if (!p) {
                    continue;
                }
                int stream = 0, format = 0, index = 0, uid = 0, fps = 0;
                api.get_stream_profile_data(p, &stream, &format, &index, &uid, &fps,
                                            &err);
                clearErr();
                int pw = 0, ph = 0;
                api.get_video_stream_resolution(p, &pw, &ph, &err);
                clearErr();
                if (stream == RealSense::StreamDepth && format == RealSense::FormatZ16
                    && pw == width && ph == height && fps == 15) {
                    depth15 = true;
                }
                if (stream != RealSense::StreamColor) {
                    continue;
                }
                ++colorProfileCount;
                {
                    QString fmt = QString::number(format);
                    if (format == RealSense::FormatRGB8) {
                        fmt = QStringLiteral("RGB8");
                    } else if (format == RealSense::FormatBGR8) {
                        fmt = QStringLiteral("BGR8");
                    } else if (format == RealSense::FormatMJPEG) {
                        fmt = QStringLiteral("MJPEG");
                    } else if (format == 4) {
                        fmt = QStringLiteral("YUYV");
                    } else if (format == 14) {
                        fmt = QStringLiteral("UYVY");
                    } else if (format == 9) {
                        fmt = QStringLiteral("Y8");
                    }
                    if (!colorFmtSeen.contains(fmt)) {
                        colorFmtSeen << fmt;
                    }
                }
                if (format != RealSense::FormatMJPEG) {
                    // USB2 降速回退到 RGB8@15 前，先确认该分辨率真有 15fps
                    if (pw == width && ph == height && fps == 15
                        && (format == RealSense::FormatRGB8
                            || format == RealSense::FormatBGR8)) {
                        colorRgb15 = true;
                    }
                    continue;
                }
                colorMjpegAll << QStringLiteral("%1x%2@%3").arg(pw).arg(ph).arg(fps);
                if (pw == width && ph == height) {
                    colorMjpegFps << QString::number(fps);
                }
            }
            if (plist) {
                api.delete_stream_profiles_list(plist);
            }
            api.delete_sensor(sensor);
        }
        if (sensors) {
            api.delete_sensor_list(sensors);
        }
        api.delete_device(dev0);
    }
    api.delete_device_list(list);

    // USB 带宽预算（USB2 上能不能跑满双流全看这里）：
    //   640x480 Z16 @30   = 18.4 MB/s   深度是 ASIC 算出的原始测量，无法压缩
    //   640x480 MJPEG @30 = 约 1.2 MB/s 彩色走传感器内置 JPEG 编码器
    //   640x480 RGB8 @30  = 27.6 MB/s   彩色未压缩（MJPEG 不可用时的回退）
    // 也就是说：MJPEG 生效时双流只占 ≈19.6 MB/s，USB2 也够跑 30fps；
    // 回退 RGB8 就是 46 MB/s，USB2 上单跑相机才勉强撑住，雷达串口再占十几
    // MB/s 就会出现"画面掉到 2 fps、深度时间戳停滞几十秒"—— 总线过载，跟 CPU
    // 无关（20 核也是这个现象）。所以只给 RGB8 回退路径保留降速到 15fps。
    void *cfg = api.create_config(&err);
    clearErr();

    int runFps = fps;
    const bool mjpegUsable = colorMjpegFps.contains(QString::number(runFps));
    bool colorMjpeg = false;
    if (mjpegUsable) {
        api.config_enable_stream(cfg, RealSense::StreamColor, -1, width, height,
                                 RealSense::FormatMJPEG, runFps, &err);
        clearErr();
        colorMjpeg = true;
    } else {
        emit info(QStringLiteral("[RealSense] %1x%2@%3 没有 MJPEG 档，彩色回退 RGB8"
                                 "（USB 上 27.6 MB/s）。该分辨率 MJPEG 支持：%4；"
                                 "设备全部 MJPEG 档：%5；彩色 profile 共 %6 条，"
                                 "格式 %7")
                      .arg(width).arg(height).arg(runFps)
                      .arg(colorMjpegFps.isEmpty()
                               ? QStringLiteral("无")
                               : colorMjpegFps.join(QStringLiteral("/"))
                                     + QStringLiteral(" fps"))
                      .arg(colorMjpegAll.isEmpty() ? QStringLiteral("无")
                                                   : colorMjpegAll.join(QStringLiteral(", ")))
                      .arg(colorProfileCount)
                      .arg(colorFmtSeen.isEmpty() ? QStringLiteral("无")
                                                  : colorFmtSeen.join(QStringLiteral("/"))));
        if (usb2 && runFps > 15) {
            if (colorRgb15 && depth15) {
                runFps = 15;
                emit info(QStringLiteral(
                    "[RealSense] 相机协商在 USB %1（不是 USB3）：RGB8 回退后双流 %2fps "
                    "已吃满这条链路（≈46 MB/s），和雷达串口同时工作会互相抢带宽。"
                    "本次自动降到 %3fps。要恢复 %2fps：把相机直插主板 USB3 口"
                    "（蓝色，不要经过 USB 集线器），并用 USB3 数据线")
                              .arg(usbTypeText.isEmpty() ? QStringLiteral("2") : usbTypeText)
                              .arg(fps)
                              .arg(runFps));
            } else {
                // 比如 848x480 / 1280x720 没有 15fps 档，硬降会直接开流失败
                emit info(QStringLiteral(
                    "[RealSense] 相机在 USB %1 且该分辨率没有 RGB8+Z16 的 15fps 档，保持 %2fps；"
                    "带宽不足时请换 USB3 口或改选 640x480 档")
                              .arg(usbTypeText.isEmpty() ? QStringLiteral("2") : usbTypeText)
                              .arg(runFps));
            }
        }
        api.config_enable_stream(cfg, RealSense::StreamColor, -1, width, height,
                                 RealSense::FormatRGB8, runFps, &err);
        clearErr();
    }
    api.config_enable_stream(cfg, RealSense::StreamDepth, -1, width, height,
                             RealSense::FormatZ16, runFps, &err);
    if (err) {
        // 以前这里直接 clearErr() 吞掉：深度请求不成立时只剩 pipeline_start
        // 报一句 "Couldn't resolve requests"，根本不知道是彩色还是深度的问题。
        emit info(QStringLiteral("[RealSense] 深度流请求不成立：%1")
                      .arg(QString::fromStdString(api.message(err))));
    }
    clearErr();

    if (colorMjpeg && usb2) {
        emit info(QStringLiteral(
            "[RealSense] 相机在 USB %1 上，但彩色走 MJPEG 后双流只占 ≈19.6 MB/s，"
            "30fps 不必降速；余量留给雷达串口")
                      .arg(usbTypeText.isEmpty() ? QStringLiteral("2") : usbTypeText));
    }
    emit profileChanged(
        QStringLiteral("RealSense %1 %2x%3@%4 + Z16 深度%5")
            .arg(colorMjpeg ? QStringLiteral("MJPEG") : QStringLiteral("RGB8"))
            .arg(width).arg(height).arg(runFps)
            .arg(runFps < fps ? QStringLiteral("（USB%1 自动降速）").arg(usbTypeText)
                              : QString()));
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

    // ---- 相机标定：彩色/深度内参、深度的米/单位、两路外参 ----
    // 从 pipeline 实际协商到的 profile 读（而不是按请求参数猜）：请求的档位
    // 可能被 SDK 换成另一条（比如 MJPEG 回退 RGB8、USB2 自动降速）。
    {
        QJsonObject cal;
        cal[QStringLiteral("source")] = QStringLiteral("RealSense");
        cal[QStringLiteral("savedAtMs")] = double(QDateTime::currentMSecsSinceEpoch());
        cal[QStringLiteral("frameTimestamp")] = QStringLiteral("global_time_unix_ms");
        QJsonObject dev;
        dev[QStringLiteral("name")] = deviceName;
        dev[QStringLiteral("serial")] = deviceSerial;
        dev[QStringLiteral("firmware")] = deviceFirmware;
        dev[QStringLiteral("usb")] = usbTypeText;
        cal[QStringLiteral("device")] = dev;

        void *streams = api.pipeline_profile_get_streams(profile, &err);
        clearErr();
        const int profileCount =
            streams ? api.get_stream_profiles_count(streams, &err) : 0;
        clearErr();
        const void *colorSp = nullptr;
        const void *depthSp = nullptr;
        int colorFps = 0, depthFps = 0;
        for (int k = 0; k < profileCount; ++k) {
            const void *sp = api.get_stream_profile(streams, k, &err);
            clearErr();
            if (!sp) {
                continue;
            }
            int stream = 0, format = 0, index = 0, uid = 0, fps = 0;
            api.get_stream_profile_data(sp, &stream, &format, &index, &uid, &fps,
                                        &err);
            clearErr();
            if (stream == RealSense::StreamColor && !colorSp) {
                colorSp = sp;
                colorFps = fps;
            } else if (stream == RealSense::StreamDepth && !depthSp) {
                depthSp = sp;
                depthFps = fps;
            }
        }

        if (colorSp) {
            RealSense::Intrinsics in;
            api.get_video_stream_intrinsics(colorSp, &in, &err);
            if (!err) {
                QJsonObject color;
                color[QStringLiteral("width")] = in.width;
                color[QStringLiteral("height")] = in.height;
                color[QStringLiteral("fps")] = colorFps;
                color[QStringLiteral("format")] =
                    colorMjpeg ? QStringLiteral("MJPEG") : QStringLiteral("RGB8");
                color[QStringLiteral("intrinsics")] = intrinsicsJson(in);
                cal[QStringLiteral("color")] = color;
            }
            clearErr();
        }
        if (depthSp) {
            RealSense::Intrinsics in;
            api.get_video_stream_intrinsics(depthSp, &in, &err);
            if (!err) {
                QJsonObject depth;
                depth[QStringLiteral("width")] = in.width;
                depth[QStringLiteral("height")] = in.height;
                depth[QStringLiteral("fps")] = depthFps;
                depth[QStringLiteral("format")] = QStringLiteral("Z16");
                depth[QStringLiteral("depthScaleMPerUnit")] = depthScale;
                depth[QStringLiteral("intrinsics")] = intrinsicsJson(in);
                cal[QStringLiteral("depth")] = depth;
            }
            clearErr();
        }
        if (colorSp && depthSp) {
            RealSense::Extrinsics c2d;
            api.get_extrinsics(colorSp, depthSp, &c2d, &err);
            const bool okC2D = !err;
            clearErr();
            RealSense::Extrinsics d2c;
            api.get_extrinsics(depthSp, colorSp, &d2c, &err);
            const bool okD2C = !err;
            clearErr();
            if (okC2D || okD2C) {
                QJsonObject ex;
                if (okC2D) {
                    ex[QStringLiteral("colorToDepth")] = extrinsicsJson(c2d);
                }
                if (okD2C) {
                    ex[QStringLiteral("depthToColor")] = extrinsicsJson(d2c);
                }
                cal[QStringLiteral("extrinsics")] = ex;
            }
        }
        if (streams) {
            api.delete_stream_profiles_list(streams);
        }
        emit calibrationReady(
            QString::fromUtf8(QJsonDocument(cal).toJson(QJsonDocument::Indented)));
        if (!cal.contains(QStringLiteral("color"))
            || !cal.contains(QStringLiteral("depth"))) {
            emit info(QStringLiteral("[RealSense] 未能读到完整内参（彩色/深度 profile）"));
        }
    }
    emit info(QStringLiteral("[RealSense] 双流 %1x%2@%3  %4 + Z16，"
                             "深度标定 %5 m/LSB，帧时间戳=墙钟")
                  .arg(width).arg(height).arg(runFps)
                  .arg(colorMjpeg ? QStringLiteral("MJPEG（USB 上已压缩）")
                                  : QStringLiteral("RGB8（未压缩）"))
                  .arg(depthScale, 0, 'g', 6));

    int timeouts = 0;
    int incomplete = 0;
    // 首帧看门狗：profile 能协商成功、但数据一帧都上不来，是「线或口不行」的
    // 典型表现（USB-C 充电线没有 SS 差分对、机箱前面板蓝口内部只接了 USB2
    // 排针），此时 wait_for_frames 会一直超时，界面上什么都没有。3 秒还没
    // 首帧就把这句话写进日志，比等 10 秒的「连续无帧」告警更有指向性。
    const qint64 startMs = QDateTime::currentMSecsSinceEpoch();
    bool firstFrameSeen = false;
    bool firstFrameWarned = false;
    bool soiWarned = false;
    // 带宽看门狗：每 3 秒统计一次实际出帧率。连续 3 个窗口都低于标称的 60%
    // 就说明这条 USB 链路喂不动当前档位（还有别的设备在抢，或者线材/口是
    // USB2），这时把原因直接写进日志，而不是让用户对着"卡住的画面"猜。
    qint64 fpsWindowStart = QDateTime::currentMSecsSinceEpoch();
    int framesInWindow = 0;
    int lowWindows = 0;
    bool stallWarned = false;
    while (!stop_->load(std::memory_order_relaxed)) {
        {
            const qint64 nowMs = QDateTime::currentMSecsSinceEpoch();
            const qint64 span = nowMs - fpsWindowStart;
            if (span >= 3000) {
                const double fpsNow = framesInWindow * 1000.0 / double(span);
                framesInWindow = 0;
                fpsWindowStart = nowMs;
                if (fpsNow < runFps * 0.6) {
                    if (++lowWindows >= 3 && !stallWarned) {
                        stallWarned = true;
                        emit info(QStringLiteral(
                            "[RealSense] 相机实际只出 %1 fps（标称 %2）：这条 USB 链路"
                            "喂不动当前档位。相机若插在 USB2 口，请直插主板 USB3 口"
                            "（不要经过 USB 集线器）并用 USB3 线；若已经是 USB3，检查"
                            "是否有其它大流量设备（雷达串口、U 盘、扩展坞）与它共用"
                            "同一个 USB 集线器/控制器")
                                      .arg(fpsNow, 0, 'f', 1)
                                      .arg(runFps));
                    }
                } else {
                    lowWindows = 0;
                }
            }
        }
        err = nullptr;
        // 250 ms 足够覆盖 30 fps 的正常帧间隔，同时把「停止」的响应上限
        // 压到 250 ms —— 原先 1000 ms 的超时会让关闭按钮偶尔卡满一秒，
        // 也让 stop() 不敢等太久，最终把仍在运行的线程留在后台（见 stop()）。
        void *frameset = api.pipeline_wait_for_frames(pipe, 250, &err);
        if (!frameset || err) {
            clearErr();
            if (frameset) {
                api.release_frame(frameset);
            }
            // 首帧一直不来：先怀疑线材/端口，而不是软件
            if (!firstFrameSeen && !firstFrameWarned
                && QDateTime::currentMSecsSinceEpoch() - startMs > 3000) {
                firstFrameWarned = true;
                emit info(QStringLiteral(
                    "[RealSense] 双流档位协商成功，但 3 秒内一帧都没拿到：数据没上来，"
                    "基本可以判定是 USB 线或端口的问题。检查两点——①数据线必须是"
                    "USB3 线（普通充电线只有 USB2 的 4 根线，没有 SS 差分对）；②端口"
                    "要真的是 USB3（机箱前面板的蓝色口常常内部只接了 USB2 排针，"
                    "设备管理器里相机挂在 ACPI(HS0x) 就是这种情况，真 USB3 是 SSxx）。"
                    "换线或换口后重新打开摄像头即可，无需重启程序"));
            }
            // 1 s 超时是停止判据的一部分，正常预览也会偶尔撞上；连续 10 次
            // （约 10 s）没有帧才说明设备真的断了。
            if (++timeouts == 10) {
                emit errorOccurred(QStringLiteral("RealSense 连续 10 秒没有出帧"));
            }
            continue;
        }
        timeouts = 0;
        firstFrameSeen = true;

        err = nullptr;
        const int count = api.embedded_frames_count(frameset, &err);
        clearErr();

        const void *colorData = nullptr;
        const void *depthData = nullptr;
        int colorBytes = 0, depthBytes = 0;
        int colorW = 0, colorH = 0, depthW = 0, depthH = 0;
        double colorTs = 0.0, depthTs = 0.0;
        bool colorIsMjpeg = false;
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
                && format == RealSense::FormatMJPEG && data && bytes > 4
                && !colorData) {
                // MJPEG：data 是传感器编好的压缩字节流，长度约 40 KB，
                // 远小于 w*h*3，绝不能按未压缩的尺寸去校验。
                colorData = data;
                colorBytes = bytes;
                colorW = w;
                colorH = h;
                colorTs = ts;
                colorIsMjpeg = true;
            } else if (stream == RealSense::StreamColor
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

        // 两路都必须到齐才发：RGB 帧号是 video.avi 的帧号，深度序列按这个
        // 帧号对齐，缺一路会让后面所有行错开一格。
        if (colorData && depthData) {
            // 深度帧可能是旧的：USB 带宽被抢光时深度流会先停，SDK 仍把上一次
            // 的深度帧塞进 frameset。这种"深度比 RGB 晚几十秒"的配对写进
            // 深度帧进了对齐队列也只会配出错位的组，所以只发 RGB、丢掉深度。
            const double skewMs = depthTs - colorTs;
            const bool staleDepth = std::fabs(skewMs) > kMaxDepthSkewMs;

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

            if (colorIsMjpeg) {
                // 压缩流原样带走：解码交给 camera-convert 线程，录制时直接
                // 透传进 AVI，整条链路不解码也不重编码。
                // 只校验 SOI（FF D8）—— MjpegAviWriter 也只认这个开头，
                // 脏数据挡在这里，别让它变成 AVI 里的一帧坏块。
                const auto *p = static_cast<const unsigned char *>(colorData);
                if (colorBytes >= 2 && p[0] == 0xFF && p[1] == 0xD8) {
                    out.rgbJpeg = QByteArray(static_cast<const char *>(colorData),
                                             qsizetype(colorBytes));
                } else if (!soiWarned) {
                    soiWarned = true;
                    emit info(QStringLiteral("[RealSense] MJPEG 帧没有 SOI 头"
                                             "（前两字节 %1 %2），该帧已丢弃")
                                  .arg(colorBytes >= 1 ? int(p[0]) : -1)
                                  .arg(colorBytes >= 2 ? int(p[1]) : -1));
                }
            } else {
                QImage rgb(colorW, colorH, QImage::Format_RGB888);
                if (!rgb.isNull()) {
                    if (rgb.bytesPerLine() == colorW * 3) {
                        // 行宽正好等于 640*3，整幅连续，一次 memcpy 就够
                        std::memcpy(rgb.bits(), colorData,
                                    std::size_t(colorW) * std::size_t(colorH) * 3);
                    } else {
                        for (int y = 0; y < colorH; ++y) {
                            std::memcpy(rgb.scanLine(y),
                                        static_cast<const unsigned char *>(colorData)
                                            + std::int64_t(y) * colorW * 3,
                                        std::size_t(colorW) * 3);
                        }
                    }
                    out.rgb = rgb;
                }
            }
            if (!staleDepth) {
                // Z16 只在本会话要写 depth.raw 时复制：614 KB/帧 × 30 fps 的
                // 内存带宽和分配抖动，只做预览时纯属浪费。
                const bool wantZ16 = recordDepth_
                                     && recordDepth_->load(std::memory_order_relaxed);
                if (wantZ16) {
                    out.depthZ16 = QByteArray(
                        static_cast<const char *>(depthData),
                        qsizetype(std::int64_t(depthW) * depthH * 2));
                }
                out.depthPreview = colorizeDepthPreview(
                    depthData, depthW, depthH, depthScale, &out.centerDistanceM);
                out.depthValid = !out.depthPreview.isNull()
                                 && (!wantZ16 || !out.depthZ16.isEmpty());
            } else {
                const int seen = stats_->staleDepth.fetch_add(1, std::memory_order_relaxed) + 1;
                if (seen == 1 || (seen % 60) == 0) {
                    emit info(QStringLiteral("[RealSense] 深度帧比 RGB 旧 %1 ms"
                                             "（累计 %2 帧）：深度流已被带宽挤停，"
                                             "这些帧只发 RGB、不写深度")
                                  .arg(qint64(-skewMs))
                                  .arg(seen));
                }
            }
            if (out.hasColor()) {
                emit frameReady(out);
                stats_->emitted.fetch_add(1, std::memory_order_relaxed);
                ++framesInWindow;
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

    QElapsedTimer teardown;
    teardown.start();
    api.pipeline_stop(pipe, &err);
    clearErr();
    const qint64 stopMs = teardown.elapsed();
    api.delete_pipeline_profile(profile);
    api.delete_pipeline(pipe);
    api.delete_config(cfg);
    api.delete_context(ctx);
    const qint64 ctxMs = teardown.elapsed() - stopMs;
    // 不在这里 FreeLibrary：librealsense 卸载 DLL 时会等它内部的线程池退出，
    // 实测多路同时跑时能耗 3 s 以上，正是「关闭摄像头卡死 / 退出闪退」的
    // 来源。保持 DLL 常驻到进程结束（操作系统会回收），只释放 pipeline/context。
    // 收尾耗时直接写日志：现场关闭慢时能看出卡在 pipeline_stop 还是 context。
    emit info(QStringLiteral("[RealSense] 收尾 pipeline_stop=%1 ms context=%2 ms")
                  .arg(stopMs).arg(ctxMs));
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

QStringList RealSenseController::supportedProfiles(QString *note)
{
    auto setNote = [note](const QString &t) {
        if (note) {
            *note = t;
        }
    };
    QStringList out;
    if (!sdkAvailable()) {
        setNote(sdkStatusText());
        return out;
    }
    RealSense::Api api;
    std::string loadErr;
    if (!api.load(QCoreApplication::applicationDirPath().toStdWString(), &loadErr)) {
        setNote(QStringLiteral("SDK 加载失败：%1").arg(QString::fromStdString(loadErr)));
        return out;
    }
    void *err = nullptr;
    void *ctx = api.create_context(RealSense::kApiVersion, &err);
    if (!ctx || err) {
        setNote(QStringLiteral("打开 RealSense context 失败（设备被占用？）：%1")
                    .arg(QString::fromStdString(api.message(err))));
        api.clear(err);
        api.unload();
        return out;
    }

    void *list = api.query_devices(ctx, &err);
    const int devCount = list ? api.get_device_count(list, &err) : 0;
    api.clear(err);

    QStringList colorKeys;  // 彩色能用 MJPEG/RGB8/BGR8 出流的档位
    QStringList depthKeys;  // Z16 深度档位
    if (devCount > 0) {
        void *dev = api.create_device(list, 0, &err);
        api.clear(err);
        if (dev) {
            void *sensors = api.query_sensors(dev, &err);
            const int sensorCount = sensors ? api.get_sensors_count(sensors, &err) : 0;
            api.clear(err);
            for (int i = 0; i < sensorCount; ++i) {
                void *sensor = api.create_sensor(sensors, i, &err);
                api.clear(err);
                if (!sensor) {
                    continue;
                }
                void *plist = api.get_stream_profiles(sensor, &err);
                api.clear(err);
                const int pcount = plist ? api.get_stream_profiles_count(plist, &err) : 0;
                api.clear(err);
                for (int k = 0; k < pcount; ++k) {
                    const void *p = api.get_stream_profile(plist, k, &err);
                    api.clear(err);
                    if (!p) {
                        continue;
                    }
                    int stream = 0, format = 0, index = 0, uid = 0, fps = 0;
                    api.get_stream_profile_data(p, &stream, &format, &index, &uid,
                                                &fps, &err);
                    api.clear(err);
                    int w = 0, h = 0;
                    api.get_video_stream_resolution(p, &w, &h, &err);
                    api.clear(err);
                    if (w <= 0 || h <= 0 || fps <= 0) {
                        continue;
                    }
                    const QString key =
                        QStringLiteral("%1x%2@%3").arg(w).arg(h).arg(fps);
                    if (stream == RealSense::StreamColor
                        && (format == RealSense::FormatMJPEG
                            || format == RealSense::FormatRGB8
                            || format == RealSense::FormatBGR8)) {
                        if (!colorKeys.contains(key)) {
                            colorKeys << key;
                        }
                    } else if (stream == RealSense::StreamDepth
                               && format == RealSense::FormatZ16) {
                        if (!depthKeys.contains(key)) {
                            depthKeys << key;
                        }
                    }
                }
                if (plist) {
                    api.delete_stream_profiles_list(plist);
                }
                api.delete_sensor(sensor);
            }
            if (sensors) {
                api.delete_sensor_list(sensors);
            }
            api.delete_device(dev);
        }
    }
    if (list) {
        api.delete_device_list(list);
    }
    api.delete_context(ctx);
    api.unload();

    if (devCount <= 0) {
        setNote(QStringLiteral("没有检测到 RealSense 设备"));
        return out;
    }
    // 采集线程只开一组双流，所以彩色与深度必须在同分辨率同帧率上都存在
    for (const QString &k : colorKeys) {
        if (depthKeys.contains(k)) {
            out << k;
        }
    }
    auto parse = [](const QString &s, int *w, int *h, int *fps) {
        const QStringList wh =
            s.section(QLatin1Char('@'), 0, 0).split(QLatin1Char('x'));
        *w = wh.value(0).toInt();
        *h = wh.value(1).toInt();
        *fps = s.section(QLatin1Char('@'), 1, 1).toInt();
    };
    std::sort(out.begin(), out.end(), [&parse](const QString &a, const QString &b) {
        int aw = 0, ah = 0, af = 0, bw = 0, bh = 0, bf = 0;
        parse(a, &aw, &ah, &af);
        parse(b, &bw, &bh, &bf);
        if (aw * ah != bw * bh) {
            return aw * ah < bw * bh;
        }
        if (af != bf) {
            return af < bf;
        }
        return a < b;
    });
    if (out.isEmpty()) {
        setNote(QStringLiteral("设备没有彩色与深度同档位的组合"));
    }
    return out;
}

RealSenseController::RealSenseController(QObject *parent)
    : QObject(parent)
{
    qRegisterMetaType<RealSenseFrame>("RealSenseFrame");
    // 线程真正结束后再回收 worker 并通知界面。pipeline_stop 约 3 s，放在
    // worker 线程里做；stop() 只负责发出停止请求，不阻塞主线程。
    connect(&thread_, &QThread::finished, this, [this]() {
        if (worker_) {
            delete worker_;
            worker_ = nullptr;
        }
        closing_ = false;
        formatText_.clear();
        deviceText_.clear();
        emit stopped();
    });
}

RealSenseController::~RealSenseController()
{
    // 本对象是窗口的 QObject 子对象，析构发生在 ~LiteMainWindow 之后：此时
    // 窗口的派生部分已经销毁，stop() 里再 emit 直连槽会访问已析构成员。
    disconnect(this, nullptr, nullptr, nullptr);
    stop();
    // pipeline_stop 实测约 3.1 s；退出路径可以等它，避免强杀 SDK 线程。
    QElapsedTimer dt;
    dt.start();
    const bool dtorDone = !thread_.isRunning() || thread_.wait(6000);
    if (!dtorDone) {
        // 驱动/DLL 卡死时的最后兜底：QThread 在运行状态下析构会 abort 整个
        // 进程，比强制终止更糟。terminate 只在进程退出路径使用。
        thread_.terminate();
        thread_.wait(1000);
    }
    if (!thread_.isRunning()) {
        delete worker_;
        worker_ = nullptr;
    }
}

bool RealSenseController::start(int width, int height, int fps)
{
    stop();
    // 上一轮线程若还在 pipeline_stop 收尾，绝不能在同一 QThread 上再
    // moveToThread / 重建 worker：旧 worker 继续回调、新 worker 抢同一线程，
    // 退出时 QThread 仍在运行会直接把进程 abort。
    if (thread_.isRunning() || closing_) {
        emit errorOccurred(QStringLiteral("相机正在关闭（SDK 收尾约 3 s），请稍后再打开"));
        return false;
    }
    if (!sdkAvailable()) {
        emit errorOccurred(sdkStatusText());
        return false;
    }

    stopRequested_.store(false, std::memory_order_relaxed);
    framesReceived_.store(0, std::memory_order_relaxed);
    stats_.emitted.store(0, std::memory_order_relaxed);
    stats_.staleDepth.store(0, std::memory_order_relaxed);
    lowBandwidth_ = false;
    calibrationJson_.clear();
    worker_ = new RealSenseWorker(&stopRequested_, &stats_, &recordDepth_);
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
                    const int i = text.lastIndexOf(QStringLiteral("USB "));
                    if (i >= 0) {
                        usbType_ = text.mid(i + 4).trimmed();
                    }
                }
                emit info(text);
            });
    connect(w, &RealSenseWorker::errorOccurred, this,
            &RealSenseController::errorOccurred);
    // 自动降速后真实档位与请求不同：这里更新对外文本，并转发给 UI
    connect(w, &RealSenseWorker::profileChanged, this,
            [this](const QString &text) {
                formatText_ = text;
                lowBandwidth_ = text.contains(QStringLiteral("自动降速"));
                emit formatChanged(text);
            });
    connect(w, &RealSenseWorker::calibrationReady, this,
            [this](const QString &json) {
                calibrationJson_ = json;
                emit calibrationReady(json);
            });
    // SDK 加载失败 / 设备掉线时 run() 会提前返回；不 quit 的话线程会一直挂着
    // 空事件循环，isRunning() 也永远是 true。
    connect(w, &RealSenseWorker::stopped, &thread_, &QThread::quit);

    // 占位文本：真正的格式（MJPEG / RGB8）要等设备协商完才知道，
    // profileChanged 一到就覆盖。
    formatText_ = QStringLiteral("RealSense 双流 %1x%2@%3 + Z16 深度")
                      .arg(width).arg(height).arg(fps);
    // 相机线程只做 SDK 取帧 + 深度伪彩，不参与串口收包；降回普通优先级，
    // 避免与华为/ TI 的高优先级收包线程抢 CPU 造成雷达端 CDC 丢包。
    thread_.start(QThread::NormalPriority);
    return true;
}

void RealSenseController::stop()
{
    if (!thread_.isRunning()) {
        // worker 由 finished 回调回收；这里不再手动删，避免和回调竞争。
        if (!closing_ && !worker_) {
            formatText_.clear();
            deviceText_.clear();
        }
        return;
    }
    stopRequested_.store(true, std::memory_order_relaxed);
    closing_ = true;
    thread_.quit();
    // 给常见情况一个短等待，线程立刻退出时调用方无感；pipeline_stop 需要
    // 约 3 s，就让它留在后台，finished 回调负责清理并发 stopped()。
    const bool done = thread_.wait(400);
    if (!done) {
        emit info(QStringLiteral("[RealSense] 正在关闭相机（SDK 收尾约 3 s，界面可继续操作）"));
    }
    formatText_.clear();
    deviceText_.clear();
}

bool RealSenseController::isRunning() const
{
    // 关闭中不再算"在采集"：帧可能还会到，但上层已停止转发/落盘。
    return thread_.isRunning() && !closing_;
}
