// RealSense 接入自检：不依赖 Qt，直接用 src/RealSenseApi.h 的动态加载层。
//
//   g++ -std=c++17 -O2 -Wall -Wextra tools/realsense_test.cpp -I src -o build/realsense_test.exe
//   ./build/realsense_test.exe [帧数，默认 60]
//
// 校验四件事：SDK 可加载、设备在线、RGB 与 Z16 深度两路都在推进、
// 帧时间戳就是墙钟（可以直接与雷达帧做最近邻对齐）。
#include "RealSenseApi.h"

#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>

using RealSense::Api;

static long long unixMsNow()
{
    FILETIME ft{};
    GetSystemTimePreciseAsFileTime(&ft);
    ULARGE_INTEGER u{};
    u.LowPart = ft.dwLowDateTime;
    u.HighPart = ft.dwHighDateTime;
    return static_cast<long long>((u.QuadPart - 116444736000000000ULL) / 10000);
}

int main(int argc, char **argv)
{
    const int wantFrames = argc > 1 ? std::atoi(argv[1]) : 60;
    int failures = 0;
    auto check = [&failures](bool ok, const char *what) {
        std::printf("  [%s] %s\n", ok ? " ok " : "FAIL", what);
        if (!ok) {
            ++failures;
        }
    };

    Api api;
    std::string loadErr;
    const bool loaded = api.load(L"", &loadErr);
    std::printf("SDK: %s\n", loaded ? RealSense::narrow(api.libraryPath).c_str()
                                    : loadErr.c_str());
    check(loaded, "realsense2.dll 加载 + 全部 C API 符号解析");
    if (!loaded) {
        return 1;
    }

    void *err = nullptr;
    const int version = api.get_api_version(&err);
    std::printf("API version: %d (期望主版本 2)\n", version);
    check(version / 10000 == 2 && err == nullptr, "API 版本兼容");
    api.clear(err);

    void *ctx = api.create_context(RealSense::kApiVersion, &err);
    check(ctx != nullptr && err == nullptr, "创建 context");
    api.clear(err);
    if (!ctx) {
        return 1;
    }

    void *list = api.query_devices(ctx, &err);
    const int devices = list ? api.get_device_count(list, &err) : 0;
    std::printf("设备数: %d\n", devices);
    check(devices > 0, "至少一台 RealSense 在线");
    api.clear(err);
    if (devices <= 0) {
        return 1;
    }
    void *dev = api.create_device(list, 0, &err);
    if (dev) {
        const char *name = api.get_device_info(dev, RealSense::InfoName, &err);
        api.clear(err);
        const char *sn = api.get_device_info(dev, RealSense::InfoSerial, &err);
        api.clear(err);
        const char *fw = api.get_device_info(dev, RealSense::InfoFirmware, &err);
        api.clear(err);
        std::printf("  name=%s  serial=%s  fw=%s\n", name ? name : "?",
                    sn ? sn : "?", fw ? fw : "?");
        api.delete_device(dev);
    }
    api.delete_device_list(list);

    void *cfg = api.create_config(&err);
    api.clear(err);
    api.config_enable_stream(cfg, RealSense::StreamDepth, -1, 640, 480,
                             RealSense::FormatZ16, 30, &err);
    api.clear(err);
    api.config_enable_stream(cfg, RealSense::StreamColor, -1, 640, 480,
                             RealSense::FormatRGB8, 30, &err);
    api.clear(err);
    void *pipe = api.create_pipeline(ctx, &err);
    api.clear(err);
    void *profile = api.pipeline_start_with_config(pipe, cfg, &err);
    std::printf("pipeline: %s\n", profile ? "已启动" : "启动失败");
    check(profile != nullptr, "RGB8 + Z16 双流启动（640x480@30）");
    api.clear(err);
    if (!profile) {
        return 1;
    }

    // 深度标定：从 pipeline profile 拿 device，找 depth sensor 读 scale
    double depthScale = RealSense::kDefaultDepthScale;
    void *profDev = api.pipeline_profile_get_device(profile, &err);
    api.clear(err);
    if (profDev) {
        void *sensors = api.query_sensors(profDev, &err);
        const int n = sensors ? api.get_sensors_count(sensors, &err) : 0;
        api.clear(err);
        for (int i = 0; i < n; ++i) {
            void *s = api.create_sensor(sensors, i, &err);
            api.clear(err);
            if (!s) {
                continue;
            }
            const int isDepth = api.is_sensor_extendable_to(
                s, RealSense::ExtensionDepthSensor, &err);
            api.clear(err);
            if (isDepth) {
                const float scale = api.get_depth_scale(s, &err);
                api.clear(err);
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
    std::printf("深度标定: %.6f m / LSB\n", depthScale);

    int depthFrames = 0, colorFrames = 0;
    unsigned long long lastDepthNum = 0, lastColorNum = 0;
    int depthChanges = 0, colorChanges = 0;
    int domainHistogram[5] = {0, 0, 0, 0, 0};
    int wallClockFrames = 0;   // 时间戳数值落在墙钟 ±2 s 内的帧数
    double firstTs = 0.0, lastTs = 0.0;
    long long maxClockDiff = 0;
    unsigned int nonzeroDepth = 0;

    for (int n = 0; n < wantFrames; ++n) {
        err = nullptr;
        void *frameset = api.pipeline_wait_for_frames(pipe, 5000, &err);
        if (!frameset || err) {
            api.clear(err);
            if (frameset) {
                api.release_frame(frameset);
            }
            continue;
        }
        err = nullptr;
        const int count = api.embedded_frames_count(frameset, &err);
        api.clear(err);
        for (int i = 0; i < count; ++i) {
            err = nullptr;
            void *f = api.extract_frame(frameset, i, &err);
            api.clear(err);
            if (!f) {
                continue;
            }
            int stream = 0, format = 0, index = 0, uid = 0, fps = 0;
            int w = 0, h = 0;
            err = nullptr;
            const void *sp = api.get_frame_stream_profile(f, &err);
            api.clear(err);
            err = nullptr;
            api.get_stream_profile_data(sp, &stream, &format, &index, &uid, &fps, &err);
            api.clear(err);
            err = nullptr;
            api.get_video_stream_resolution(sp, &w, &h, &err);
            api.clear(err);
            err = nullptr;
            const double ts = api.get_frame_timestamp(f, &err);
            api.clear(err);
            err = nullptr;
            const int domain = api.get_frame_timestamp_domain(f, &err);
            api.clear(err);
            err = nullptr;
            const auto num = api.get_frame_number(f, &err);
            api.clear(err);
            err = nullptr;
            const int bytes = api.get_frame_data_size(f, &err);
            api.clear(err);
            err = nullptr;
            const void *data = api.get_frame_data(f, &err);
            api.clear(err);

            if (domain >= 0 && domain < 5) {
                ++domainHistogram[domain];
            }
            // 关键判据：D4xx 在 Windows 上把帧时间戳报成 GLOBAL_TIME/SYSTEM_TIME
            // 枚举未必一致，但数值就是 Unix 毫秒墙钟。只要它与本机时钟相差很小，
            // 就能直接和雷达帧（QDateTime::currentMSecsSinceEpoch）做最近邻对齐，
            // 不需要 FrameClock 拟合。
            const long long diff = static_cast<long long>(ts) - unixMsNow();
            const long long absDiff = diff >= 0 ? diff : -diff;
            if (absDiff > maxClockDiff) {
                maxClockDiff = absDiff;
            }
            if (absDiff < 2000) {
                ++wallClockFrames;
            }
            if (firstTs == 0.0) {
                firstTs = ts;
            }
            lastTs = ts;

            if (stream == RealSense::StreamDepth && format == RealSense::FormatZ16
                && data && bytes >= w * h * 2) {
                ++depthFrames;
                if (num != lastDepthNum) {
                    ++depthChanges;
                    lastDepthNum = num;
                }
                const auto *z = static_cast<const std::uint16_t *>(data);
                // 中心 1/4 区域抽样，确认不是全零的空帧
                for (int y = h / 4; y < h * 3 / 4; y += 8) {
                    for (int x = w / 4; x < w * 3 / 4; x += 8) {
                        if (z[y * w + x] != 0) {
                            ++nonzeroDepth;
                        }
                    }
                }
            } else if (stream == RealSense::StreamColor && format == RealSense::FormatRGB8
                       && data && bytes >= w * h * 3) {
                ++colorFrames;
                if (num != lastColorNum) {
                    ++colorChanges;
                    lastColorNum = num;
                }
            }
            api.release_frame(f);
        }
        api.release_frame(frameset);
    }

    std::printf("抓取: depth=%d 帧（帧号变化 %d）  color=%d 帧（帧号变化 %d）\n",
                depthFrames, depthChanges, colorFrames, colorChanges);
    std::printf("时间戳: %.3f -> %.3f（跨度 %.1f ms），域分布 hw/sys/global=%d/%d/%d，"
                "落在墙钟 ±2s 内 %d 帧，最大差 %lld ms\n",
                firstTs, lastTs, lastTs - firstTs, domainHistogram[0],
                domainHistogram[1], domainHistogram[2], wallClockFrames, maxClockDiff);
    std::printf("深度非零像素抽样: %u 个\n", nonzeroDepth);

    check(depthFrames > 0 && colorFrames > 0, "两路都有数据帧");
    check(depthChanges > depthFrames / 2, "深度帧持续推进（不是重复同一帧）");
    check(colorChanges > colorFrames / 2, "RGB 帧持续推进");
    check(nonzeroDepth > 0, "深度值非全零");
    check(wallClockFrames == depthFrames + colorFrames && maxClockDiff < 2000,
          "帧时间戳就是墙钟（可直接与雷达帧最近邻对齐，无需时钟拟合）");

    api.pipeline_stop(pipe, &err);
    api.clear(err);
    api.delete_pipeline_profile(profile);
    api.delete_pipeline(pipe);
    api.delete_config(cfg);
    api.delete_context(ctx);
    api.unload();

    std::printf("\n结果：%s\n", failures == 0 ? "全部正常" : "有失败项");
    return failures == 0 ? 0 : 1;
}
