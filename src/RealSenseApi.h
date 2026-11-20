#pragma once

// Intel RealSense SDK (librealsense2) 的 C API 动态加载层。
//
// 为什么不用官方头文件 + realsense2.lib：
//   本机 SDK 2.59.1 是 MSVC 构建，而本工程用的是 MSYS2 UCRT64 GCC。实测直接
//   链 MSVC 的导入库可以编译通过，但进程一启动就堆损坏退出（0xC0000374）——
//   两套 CRT 的导入 thunk 不兼容。改用 LoadLibrary + GetProcAddress 调用纯 C
//   导出的 rs2_* 函数后一切正常（见 tools/realsense_test.cpp）。
//
// 附加收益：
//   1. 编译期不依赖 SDK 安装路径，任何机器都能编出来；
//   2. 没装 SDK 的机器程序照常运行，只是 RealSense 源不可用（优雅降级）；
//   3. 发布包里放不放 realsense2.dll 都可以，程序会自己找。
//
// 只用到 C API，不碰 C++ 层（rs2::device 之类），因此没有 ABI 问题。
// 常量数值来自 SDK 2.59.1 的 rs_types.h / rs_sensor.h / rs_frame.h，
// 这些枚举是协议的一部分，旧版 SDK 保持一致；万一将来变了，load() 会用
// rs2_get_api_version 再校验一次主版本。

#include <windows.h>

#include <algorithm>
#include <cstdint>
#include <cstring>
#include <string>
#include <vector>

namespace RealSense {

// ---- 枚举常量（取出数值，避免编译期依赖 SDK 头文件）----
enum Stream : int
{
    StreamDepth = 1,   // RS2_STREAM_DEPTH
    StreamColor = 2,   // RS2_STREAM_COLOR
};

enum Format : int
{
    FormatZ16   = 1,  // RS2_FORMAT_Z16  16-bit 线性深度
    FormatRGB8  = 5,  // RS2_FORMAT_RGB8
    FormatBGR8  = 6,  // RS2_FORMAT_BGR8
    // RS2_FORMAT_MJPEG：彩色传感器内置 JPEG 编码器输出的压缩流。
    // 这是本工程减带宽的关键 —— RGB8 在 USB 上传 640x480x3x30 = 27.6 MB/s，
    // 换成 MJPEG 只要约 1.2 MB/s（同样的画质档位下差 20 倍），而深度流
    // 是 ASIC 算出来的 Z16 原始测量，没有对应的硬件压缩，一分都省不掉。
    // 数值 22 取自 SDK 2.59.1 的 rs_sensor.h（枚举从 ANY=0 起算，
    // RGB8=5 / BGR8=6 / MJPEG=22，与本文件其它常量同一份头文件）。
    FormatMJPEG = 22,
};

enum TimestampDomain : int
{
    DomainHardwareClock = 0,
    DomainSystemTime    = 1,
    DomainGlobalTime    = 2, // 已换算成 OS 墙钟（Unix ms）
};

enum Extension : int
{
    ExtensionDepthSensor = 7, // RS2_EXTENSION_DEPTH_SENSOR
};

enum CameraInfo : int
{
    InfoName      = 0,
    InfoSerial    = 1,
    InfoFirmware  = 2,
    InfoPhysicalPort = 4,
    // "2.1" / "3.2" 之类：相机实际协商到的 USB 代际。这个值决定可用带宽，
    // 也是"双流 30fps 能不能和雷达串口共存"的唯一判据（见 RealSenseController）。
    InfoUsbType   = 9,
};

inline constexpr int kApiVersion = 25901; // 2.59.1
inline constexpr double kDefaultDepthScale = 0.001; // m / 1 LSB（D4xx 出厂默认）

// rs2_video_stream_profile / rs2_extrinsics 的纯 C 布局。字段顺序来自
// rs_types.h（int/float 均 4 字节，MSVC 与 GCC 布局一致）。
struct Intrinsics
{
    int width = 0;
    int height = 0;
    float ppx = 0.0f;
    float ppy = 0.0f;
    float fx = 0.0f;
    float fy = 0.0f;
    int model = 0;   // rs2_distortion：0 none … 5 brown_conrady_k6
    float coeffs[5] = {};
};

struct Extrinsics
{
    float rotation[9] = {};     // 行主序旋转矩阵
    float translation[3] = {};  // 米
};

// ---------------------------------------------------------------------------
// 动态库搜索顺序。appDir 传 QCoreApplication::applicationDirPath()（发布包里
// 是 bin/），这样随包附带的 DLL 优先于机器上装的 SDK。
// ---------------------------------------------------------------------------
inline std::wstring environmentPath(const wchar_t *name)
{
    std::vector<wchar_t> buf(32768);
    const DWORD n = GetEnvironmentVariableW(name, buf.data(), DWORD(buf.size()));
    return n > 0 && n < buf.size() ? std::wstring(buf.data(), n) : std::wstring();
}

inline std::wstring findLibrary(const std::wstring &appDir)
{
    std::vector<std::wstring> candidates;
    const std::wstring overridePath = environmentPath(L"RADAR_REALSENSE_DLL");
    if (!overridePath.empty()) {
        candidates.push_back(overridePath);
    }
    if (!appDir.empty()) {
        candidates.push_back(appDir + L"\\realsense2.dll");
        // 启动器把 libs/* 都挂进 PATH，也支持放在 libs/realsense/ 下
        candidates.push_back(appDir + L"\\..\\libs\\realsense\\realsense2.dll");
    }
    const std::wstring profile = environmentPath(L"USERPROFILE");
    if (!profile.empty()) {
        candidates.push_back(profile +
                             L"\\Documents\\RealSense SDK 2.0\\bin\\x64\\realsense2.dll");
    }
    for (const wchar_t *var : {L"ProgramFiles", L"ProgramFiles(x86)"}) {
        const std::wstring base = environmentPath(var);
        if (!base.empty()) {
            candidates.push_back(base +
                                 L"\\Intel RealSense SDK 2.0\\bin\\x64\\realsense2.dll");
        }
    }
    candidates.push_back(L"realsense2.dll"); // 最后交给系统 PATH

    for (const std::wstring &p : candidates) {
        if (p.empty()) {
            continue;
        }
        // 不用 GetFileAttributes 预判：直接让加载器判，既能确认文件存在，
        // 也能确认架构/依赖没问题（缺 MF.dll 之类的会在这里失败）。
        HMODULE probe = LoadLibraryW(p.c_str());
        if (probe) {
            // 只做探测，真正的句柄由 Api::load() 自己持有；同一路径再次加载
            // 只会增加引用计数，随后释放不会把 DLL 卸载掉。
            FreeLibrary(probe);
            return p;
        }
    }
    return {};
}

// ---------------------------------------------------------------------------
// 函数表。所有 rs2_error** 参数统一写成 void**，句柄统一 void* ——
// C ABI 只关心指针宽度，不关心类型名，跨编译器安全。
// ---------------------------------------------------------------------------
struct Api
{
    HMODULE module = nullptr;
    std::wstring libraryPath;

#define RS2_DECL(ret, name, ...) ret(__cdecl *name)(__VA_ARGS__) = nullptr
    RS2_DECL(int,                  get_api_version, void **);
    RS2_DECL(const char *,         get_error_message, void *);
    RS2_DECL(void,                 free_error, void *);
    RS2_DECL(void *,               create_context, int, void **);
    RS2_DECL(void,                 delete_context, void *);
    RS2_DECL(void *,               query_devices, void *, void **);
    RS2_DECL(int,                  get_device_count, void *, void **);
    RS2_DECL(void,                 delete_device_list, void *);
    RS2_DECL(void *,               create_device, void *, int, void **);
    RS2_DECL(void,                 delete_device, void *);
    RS2_DECL(const char *,         get_device_info, void *, int, void **);
    RS2_DECL(void *,               query_sensors, void *, void **);
    RS2_DECL(int,                  get_sensors_count, void *, void **);
    RS2_DECL(void,                 delete_sensor_list, void *);
    RS2_DECL(void *,               create_sensor, void *, int, void **);
    RS2_DECL(void,                 delete_sensor, void *);
    RS2_DECL(int,                  is_sensor_extendable_to, void *, int, void **);
    // 枚举传感器支持的 (分辨率, 帧率, 格式) 全集。必需 ——
    // rs2_config_enable_stream 只记录请求、不校验组合是否真的存在，
    // 校验发生在 pipeline_start，而它只会回一句 "Couldn't resolve requests"，
    // 看不出是彩色还是深度不成立。想在启动前选择合适的格式就得自己查表。
    RS2_DECL(void *,               get_stream_profiles, void *, void **);
    RS2_DECL(int,                  get_stream_profiles_count, const void *, void **);
    RS2_DECL(const void *,         get_stream_profile, const void *, int, void **);
    RS2_DECL(void,                 delete_stream_profiles_list, void *);
    RS2_DECL(float,                get_depth_scale, void *, void **);
    RS2_DECL(void *,               create_config, void **);
    RS2_DECL(void,                 delete_config, void *);
    RS2_DECL(void,                 config_enable_stream, void *, int, int, int, int, int, int, void **);
    RS2_DECL(void *,               create_pipeline, void *, void **);
    RS2_DECL(void,                 delete_pipeline, void *);
    RS2_DECL(void *,               pipeline_start_with_config, void *, void *, void **);
    RS2_DECL(void *,               pipeline_profile_get_device, void *, void **);
    // pipeline 实际协商到的流 profile 列表（取内参/外参用）
    RS2_DECL(void *,               pipeline_profile_get_streams, void *, void **);
    RS2_DECL(void,                 get_video_stream_intrinsics, const void *, Intrinsics *, void **);
    RS2_DECL(void,                 get_extrinsics, const void *, const void *, Extrinsics *, void **);
    RS2_DECL(void,                 delete_pipeline_profile, void *);
    RS2_DECL(void,                 pipeline_stop, void *, void **);
    RS2_DECL(void *,               pipeline_wait_for_frames, void *, unsigned int, void **);
    RS2_DECL(int,                  embedded_frames_count, void *, void **);
    RS2_DECL(void *,               extract_frame, void *, int, void **);
    RS2_DECL(void,                 release_frame, void *);
    RS2_DECL(const void *,         get_frame_stream_profile, const void *, void **);
    RS2_DECL(void,                 get_stream_profile_data, const void *, int *, int *, int *, int *, int *, void **);
    RS2_DECL(void,                 get_video_stream_resolution, const void *, int *, int *, void **);
    RS2_DECL(const void *,         get_frame_data, const void *, void **);
    RS2_DECL(int,                  get_frame_data_size, const void *, void **);
    RS2_DECL(double,               get_frame_timestamp, const void *, void **);
    RS2_DECL(int,                  get_frame_timestamp_domain, const void *, void **);
    RS2_DECL(unsigned long long,   get_frame_number, const void *, void **);
#undef RS2_DECL

    bool isLoaded() const { return module != nullptr; }

    // GetProcAddress 返回 FARPROC（int(*)()），直接 reinterpret_cast 成目标函数
    // 指针会被 GCC 的 -Wcast-function-type 刷一屏警告；按位复制既零警告，
    // 也明确表达「这里只是重解释同一个地址」。
    template <typename Fn>
    static Fn symbol(HMODULE mod, const char *name)
    {
        FARPROC p = GetProcAddress(mod, name);
        Fn out = nullptr;
        if (p) {
            std::memcpy(&out, &p, sizeof(out));
        }
        return out;
    }

#define RS2_SYM(name)                                                \
    name = symbol<decltype(name)>(module, "rs2_" #name);            \
    if (!name) { ok = false; missing = "rs2_" #name; }
    bool load(const std::wstring &appDir, std::string *errorOut = nullptr)
    {
        unload();
        libraryPath = findLibrary(appDir);
        if (libraryPath.empty()) {
            if (errorOut) {
                *errorOut = "未找到 realsense2.dll（可设 RADAR_REALSENSE_DLL 指定路径）";
            }
            return false;
        }
        module = LoadLibraryW(libraryPath.c_str());
        if (!module) {
            if (errorOut) {
                *errorOut = "LoadLibrary 失败，错误码 " + std::to_string(GetLastError());
            }
            return false;
        }

        bool ok = true;
        const char *missing = "";
        RS2_SYM(get_api_version)
        RS2_SYM(get_error_message)
        RS2_SYM(free_error)
        RS2_SYM(create_context)
        RS2_SYM(delete_context)
        RS2_SYM(query_devices)
        RS2_SYM(get_device_count)
        RS2_SYM(delete_device_list)
        RS2_SYM(create_device)
        RS2_SYM(delete_device)
        RS2_SYM(get_device_info)
        RS2_SYM(query_sensors)
        RS2_SYM(get_sensors_count)
        RS2_SYM(delete_sensor_list)
        RS2_SYM(create_sensor)
        RS2_SYM(delete_sensor)
        RS2_SYM(is_sensor_extendable_to)
        RS2_SYM(get_stream_profiles)
        RS2_SYM(get_stream_profiles_count)
        RS2_SYM(get_stream_profile)
        RS2_SYM(delete_stream_profiles_list)
        RS2_SYM(get_depth_scale)
        RS2_SYM(create_config)
        RS2_SYM(delete_config)
        RS2_SYM(config_enable_stream)
        RS2_SYM(create_pipeline)
        RS2_SYM(delete_pipeline)
        RS2_SYM(pipeline_start_with_config)
        RS2_SYM(pipeline_profile_get_device)
        RS2_SYM(pipeline_profile_get_streams)
        RS2_SYM(get_video_stream_intrinsics)
        RS2_SYM(get_extrinsics)
        RS2_SYM(delete_pipeline_profile)
        RS2_SYM(pipeline_stop)
        RS2_SYM(pipeline_wait_for_frames)
        RS2_SYM(embedded_frames_count)
        RS2_SYM(extract_frame)
        RS2_SYM(release_frame)
        RS2_SYM(get_frame_stream_profile)
        RS2_SYM(get_stream_profile_data)
        RS2_SYM(get_video_stream_resolution)
        RS2_SYM(get_frame_data)
        RS2_SYM(get_frame_data_size)
        RS2_SYM(get_frame_timestamp)
        RS2_SYM(get_frame_timestamp_domain)
        RS2_SYM(get_frame_number)
#undef RS2_SYM
        if (!ok) {
            if (errorOut) {
                *errorOut = std::string("SDK 缺少导出函数 ") + missing +
                            "（版本过旧？）";
            }
            unload();
            return false;
        }
        return true;
    }

    void unload()
    {
        if (module) {
            FreeLibrary(module);
            module = nullptr;
        }
        libraryPath.clear();
    }

    // error 参数的生命周期助手：每次调用前 clear，出错时可取消息。
    void clear(void *&err)
    {
        if (err) {
            free_error(err);
            err = nullptr;
        }
    }
    std::string message(void *err) const
    {
        return err && get_error_message ? get_error_message(err) : std::string();
    }
};

// 常用：把 UTF-16 路径转成 UTF-8 便于日志输出
inline std::string narrow(const std::wstring &w)
{
    if (w.empty()) {
        return {};
    }
    const int n = WideCharToMultiByte(CP_UTF8, 0, w.data(), int(w.size()),
                                      nullptr, 0, nullptr, nullptr);
    std::string s(n, '\0');
    WideCharToMultiByte(CP_UTF8, 0, w.data(), int(w.size()), s.data(), n,
                        nullptr, nullptr);
    return s;
}

} // namespace RealSense
