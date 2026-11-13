// RealSense USB 带宽探针（不依赖 Qt，也不做任何图像处理）
//
// 用途：判断「相机没出帧」到底是相机/链路的问题，还是我们程序的问题。
// 它只做 wait_for_frames + 数帧号（不做 toImage、不做伪彩、不落盘），
// 所以它跑出来的帧率就是这条 USB 链路能给到的上限。
//
//   g++ -std=c++17 -O2 -Wall -Wextra tools/realsense_bw_test.cpp -I src
//       -o build/realsense_bw_test.exe
//   ./build/realsense_bw_test.exe [宽 高 标称fps 秒数]      # 默认 640 480 30 10
//
// 判据：每秒实际帧数。D435i 在 USB3 口应稳定在标称值；在 USB2 口上
// 640x480 Z16+RGB8@30 合计 46 MB/s，单跑勉强够，再叠加雷达串口就会掉。
#include "RealSenseApi.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <ctime>
#include <vector>

namespace {

struct StreamCounter
{
    unsigned long long last = 0;
    int perSecond = 0;
    int total = 0;

    void onFrame(unsigned long long no)
    {
        if (no != last) {
            last = no;
            ++perSecond;
            ++total;
        }
    }
};

} // namespace

int main(int argc, char **argv)
{
    const int w = argc > 1 ? std::atoi(argv[1]) : 640;
    const int h = argc > 2 ? std::atoi(argv[2]) : 480;
    const int fps = argc > 3 ? std::atoi(argv[3]) : 30;
    const int seconds = argc > 4 ? std::atoi(argv[4]) : 10;

    RealSense::Api api;
    std::string err;
    if (!api.load(L".", &err)) {
        std::printf("SDK 加载失败: %s\n", err.c_str());
        return 1;
    }

    void *e = nullptr;
    void *ctx = api.create_context(RealSense::kApiVersion, &e);
    void *list = ctx ? api.query_devices(ctx, &e) : nullptr;
    const int devCount = list ? api.get_device_count(list, &e) : 0;
    if (devCount <= 0) {
        std::printf("没有检测到 RealSense 设备\n");
        return 1;
    }
    void *dev = api.create_device(list, 0, &e);
    const char *usb = dev ? api.get_device_info(dev, RealSense::InfoUsbType, &e) : nullptr;
    const char *name = dev ? api.get_device_info(dev, RealSense::InfoName, &e) : nullptr;
    std::printf("设备: %s   USB 类型: %s\n", name ? name : "?", usb ? usb : "?");
    if (dev) {
        api.delete_device(dev);
    }
    api.delete_device_list(list);

    void *cfg = api.create_config(&e);
    api.config_enable_stream(cfg, RealSense::StreamDepth, -1, w, h,
                             RealSense::FormatZ16, fps, &e);
    api.config_enable_stream(cfg, RealSense::StreamColor, -1, w, h,
                             RealSense::FormatRGB8, fps, &e);
    void *pipe = api.create_pipeline(ctx, &e);
    void *prof = api.pipeline_start_with_config(pipe, cfg, &e);
    if (!prof || e) {
        std::printf("启动双流失败: %s\n", api.message(e).c_str());
        return 1;
    }
    api.clear(e);

    const double mbPerSec = (double(w) * h * 2 + double(w) * h * 3) * fps / 1e6;
    std::printf("请求 %dx%d Z16 + RGB8 @%dfps，理论负载 %.1f MB/s\n",
                w, h, fps, mbPerSec);

    StreamCounter color, depth;
    std::vector<int> colorSamples, depthSamples;
    double worstSkewMs = 0.0;
    const long long start = (long long)std::time(nullptr);
    int sec = 0;
    while (true) {
        void *fs = api.pipeline_wait_for_frames(pipe, 1000, &e);
        api.clear(e);
        if (!fs) {
            continue;
        }
        const int count = api.embedded_frames_count(fs, &e);
        api.clear(e);
        double colorTs = 0.0, depthTs = 0.0;
        bool hasColor = false, hasDepth = false;
        for (int i = 0; i < count; ++i) {
            void *f = api.extract_frame(fs, i, &e);
            api.clear(e);
            if (!f) {
                continue;
            }
            int stream = 0, format = 0, index = 0, uid = 0, sfps = 0;
            const void *sp = api.get_frame_stream_profile(f, &e);
            api.clear(e);
            api.get_stream_profile_data(sp, &stream, &format, &index, &uid, &sfps, &e);
            api.clear(e);
            const double ts = api.get_frame_timestamp(f, &e);
            api.clear(e);
            const unsigned long long no = api.get_frame_number(f, &e);
            api.clear(e);
            if (stream == RealSense::StreamColor) {
                color.onFrame(no);
                if (!hasColor) {
                    colorTs = ts;
                    hasColor = true;
                }
            } else if (stream == RealSense::StreamDepth) {
                depth.onFrame(no);
                if (!hasDepth) {
                    depthTs = ts;
                    hasDepth = true;
                }
            }
            api.release_frame(f);
        }
        api.release_frame(fs);

        // 同一 frameset 里深度比彩色旧多少：带宽不足时深度流会先停，
        // 这个值会一路涨到几十秒（SDK 复用上一帧深度）。
        if (hasColor && hasDepth) {
            const double skew = colorTs - depthTs; // 深度落后 = 正值
            if (skew > worstSkewMs) {
                worstSkewMs = skew;
            }
        }

        const int now = int((long long)std::time(nullptr) - start);
        if (now != sec) {
            std::printf("  t=%2ds  彩色 %2d 帧/s  深度 %2d 帧/s  深度最多滞后 %.0f ms\n",
                        sec, color.perSecond, depth.perSecond, worstSkewMs);
            std::fflush(stdout);
            sec = now;
            colorSamples.push_back(color.perSecond);
            depthSamples.push_back(depth.perSecond);
            color.perSecond = 0;
            depth.perSecond = 0;
            worstSkewMs = 0.0;
            if (sec >= seconds) {
                break;
            }
        }
    }

    api.pipeline_stop(pipe, &e);
    api.clear(e);
    api.delete_pipeline_profile(prof);
    api.delete_pipeline(pipe);
    api.delete_config(cfg);
    api.delete_context(ctx);
    api.unload();

    // 稳态帧率取前 2 秒之后的中位数：头一两只秒包含启动同步（SDK 要凑齐
    // 两路的第一个 frameset），拿总量算平均值会系统性偏低。
    auto medianFrom = [](std::vector<int> v, std::size_t skip) {
        if (v.size() <= skip) {
            return 0;
        }
        v.erase(v.begin(), v.begin() + std::ptrdiff_t(skip));
        std::sort(v.begin(), v.end());
        return v[v.size() / 2];
    };
    const int colorFps = medianFrom(colorSamples, 2);
    const int depthFps = medianFrom(depthSamples, 2);
    std::printf("稳态: 彩色 %d 帧/s  深度 %d 帧/s（标称 %d）\n",
                colorFps, depthFps, fps);
    // 允许 10% 余量：1 秒窗口的边界本身就会少一两帧
    const bool ok = std::min(colorFps, depthFps) >= int(fps * 0.9);
    std::printf("%s\n", ok ? "结论: 这条链路能喂满当前档位"
                           : "结论: 链路喂不满当前档位（降低帧率/分辨率，或换 USB3 口）");
    return ok ? 0 : 1;
}
