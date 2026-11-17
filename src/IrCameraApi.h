#pragma once

// 红外热像模组（GUIDE mini212 / Mars，USB VID_04B4&PID_F7F7）SDK 动态加载层。
//
// 设计要点（参照 RealSenseApi.h，已在本机用 tools/ir_probe.cpp 真机验证）：
//   · 只加载 DLL 中真实存在的导出；头文件声明的 guide_usb_get_devcount 在 DLL 里
//     并不存在，绝不调用。设备在线用 Windows SetupAPI 枚举硬件 ID 判断。
//   · 回调是 __stdcall，跑在 SDK 自己的线程里，指针只在回调期间有效 —— 上层
//     必须在回调里立刻 memcpy，且不能在回调里碰 UI。
//   · x64 下函数指针必须声明完整签名（特别是 sendcommand 的指针参数），否则
//     指针被当 32 位整数截断而崩溃。
//   · GuideUSB2LiveStream.dll 依赖 libusb0.dll：用 LoadLibraryEx 带
//     LOAD_LIBRARY_SEARCH_DLL_LOAD_DIR，让加载器优先在 DLL 同目录找依赖。
//   · 进程必须 64 位；32 位进程加载这个 DLL 会失败（错误 193）。
//   · 实测 SDK 在 closestream/exit 后仍有后台线程存活，FreeLibrary 会让这些
//     残留回调跳到已卸载地址，触发 0xC0000005（故障模块显示
//     GuideUSB2LiveStream.dll_unloaded）。因此 DLL 进程级常驻，绝不
//     FreeLibrary；由系统映射 retained 到进程退出。
//   · 会话本身必须按手册 §4 每轮走完整周期：initial ... closestream -> exit。
//     只 initial 一次、关闭仅 closestream（不 exit）会导致同一进程内第二次
//     openstream 失败（现场现象：关一次后无法再开）。exit 与 FreeLibrary 是
//     两件事：崩溃源于后者，不能为了避崩把 exit 也删掉。

#include <windows.h>
#include <setupapi.h>
#include <initguid.h>
#include <devguid.h>

#include <cstring>
#include <string>
#include <vector>

namespace ircam
{

// ---- 与 DLL 内存布局一致的 ABI 类型 ----
enum GuideVideoMode { GuideRaw = 2 };
enum GuideDeviceStatus { DeviceConnectOk = 1, DeviceDisconnectOk = -1 };

struct DeviceInfo
{
    int width;
    int height;
    int videoMode;   // GuideRaw
};

struct FrameData
{
    int frameWidth;
    int frameHeight;
    BYTE *frameRgbData;      int frameRgbDataLength;
    short *frameSrcData;     int frameSrcDataLength;   // 元素个数（= w*h），非字节数
    short *frameYuvData;     int frameYuvDataLength;
    short *paramLine;        int paramLineLength;
};

struct SerialData
{
    BYTE *serialRecvData;
    int serialRecvDataLength;
};

using FrameCb = int(__stdcall *)(FrameData *);
using StatusCb = int(__stdcall *)(int);
using SerialCb = int(__stdcall *)(SerialData *);

// ---- 12 字节命令（顺序错误会静默失败）：快门补偿 -> RAW -> 查询 ----
inline const unsigned char kCmdShutter[12] = {0x55,0xAA,0x07,0x02,0x01,0x08,0,0,0,0x01,0x0D,0xF0};
inline const unsigned char kCmdRaw[12]     = {0x55,0xAA,0x07,0x02,0x01,0x03,0,0,0,0x02,0x05,0xF0};
inline const unsigned char kCmdQuery[12]   = {0x55,0xAA,0x07,0x02,0x01,0x80,0,0,0,0x00,0x84,0xF0};

inline std::wstring environmentPath(const wchar_t *name)
{
    std::vector<wchar_t> buf(32768);
    const DWORD n = GetEnvironmentVariableW(name, buf.data(), DWORD(buf.size()));
    return n > 0 && n < buf.size() ? std::wstring(buf.data(), n) : std::wstring();
}

// 搜索顺序：环境变量覆盖 -> 程序目录（发布包 bin/）-> 程序上级 IRC/ -> 系统 PATH。
// 用 LoadLibraryEx 直接探测（带 DLL_LOAD_DIR），既能确认文件存在，也能确认架构与
// 依赖（缺 libusb0.dll 会在这里失败）。
inline std::wstring findLibrary(const std::wstring &appDir)
{
    std::vector<std::wstring> candidates;
    const std::wstring overridePath = environmentPath(L"RADAR_IR_DLL");
    if (!overridePath.empty()) {
        candidates.push_back(overridePath);
    }
    if (!appDir.empty()) {
        candidates.push_back(appDir + L"\\GuideUSB2LiveStream.dll");
        candidates.push_back(appDir + L"\\..\\IRC\\GuideUSB2LiveStream.dll");
    }
    candidates.push_back(L"GuideUSB2LiveStream.dll");  // 交给系统 PATH

    for (const std::wstring &p : candidates) {
        if (p.empty()) {
            continue;
        }
        HMODULE probe = LoadLibraryExW(
            p.c_str(), nullptr, LOAD_LIBRARY_SEARCH_DLL_LOAD_DIR | LOAD_LIBRARY_SEARCH_DEFAULT_DIRS);
        if (probe) {
            FreeLibrary(probe);
            return p;
        }
    }
    return {};
}

// 设备是否在线：SetupAPI 枚举 USB 设备，匹配硬件 ID 里的 VID_04B4&PID_F7F7。
// SDK 没有 devcount；更关键的是「没设备时 openstream 仍可能返回 0，随后关流/卸载
// 崩溃」，所以开流前必须先探测，宁可不启动也不要把主程序带崩。
inline bool devicePresent()
{
    // 直接枚举 USB 设备类（不需要 GUID_DEVINTERFACE_USB_DEVICE，省一个头文件）。
    // 逐个读 SPDRP_HARDWAREID / SPDRP_DEVICE_HWID，匹配 VID_04B4&PID_F7F7。
    HDEVINFO info = SetupDiGetClassDevsW(&GUID_DEVCLASS_USB, nullptr, nullptr, DIGCF_PRESENT);
    if (info == INVALID_HANDLE_VALUE) {
        return false;
    }
    bool found = false;
    SP_DEVINFO_DATA dev;
    dev.cbSize = sizeof(dev);
    for (DWORD i = 0; !found && SetupDiEnumDeviceInfo(info, i, &dev); ++i) {
        for (DWORD prop : {SPDRP_HARDWAREID, SPDRP_COMPATIBLEIDS}) {
            DWORD size = 0;
            if (SetupDiGetDeviceRegistryPropertyW(info, &dev, prop,
                                                  nullptr, nullptr, 0, &size) || size == 0) {
                continue;
            }
            std::vector<BYTE> buf(size);
            if (!SetupDiGetDeviceRegistryPropertyW(info, &dev, prop,
                    nullptr, buf.data(), DWORD(buf.size()), nullptr)) {
                continue;
            }
            const wchar_t *p = reinterpret_cast<const wchar_t *>(buf.data());
            for (; *p; p += std::wcslen(p) + 1) {
                if (std::wstring(p).find(L"VID_04B4&PID_F7F7") != std::wstring::npos) {
                    found = true;
                    break;
                }
            }
            if (found) {
                break;
            }
        }
    }
    SetupDiDestroyDeviceInfoList(info);
    return found;
}

// ---- 函数表：GetProcAddress 后按精确签名 reinterpret（x64 指针安全）----
struct Api
{
    HMODULE module = nullptr;
    std::wstring libraryPath;

    int (*initial)() = nullptr;
    int (*getserialdata)(int, SerialCb) = nullptr;
    int (*sendcommand)(char *, int) = nullptr;
    int (*openstream)(DeviceInfo *, FrameCb, StatusCb) = nullptr;
    int (*closestream)() = nullptr;
    int (*exit)() = nullptr;
    int (*setpalette)(int) = nullptr;   // 可选，导出确认存在

    bool load(const std::wstring &path)
    {
        if (module) {
            return true;
        }
        // 带 DLL_LOAD_DIR：libusb0.dll 与 SDK 同目录时能被找到
        std::wstring dir = path;
        const size_t slash = dir.find_last_of(L"/\\");
        if (slash != std::wstring::npos) {
            dir.resize(slash);
            SetDllDirectoryW(dir.c_str());
        }
        module = LoadLibraryExW(path.c_str(), nullptr,
                    LOAD_LIBRARY_SEARCH_DLL_LOAD_DIR | LOAD_LIBRARY_SEARCH_DEFAULT_DIRS);
        if (!module) {
            return false;
        }
        // GCC 下 void* -> 函数指针需要 reinterpret_cast
        initial       = reinterpret_cast<decltype(initial)>(GetProcAddress(module, "guide_usb_initial"));
        getserialdata = reinterpret_cast<decltype(getserialdata)>(GetProcAddress(module, "guide_usb_getserialdata"));
        sendcommand   = reinterpret_cast<decltype(sendcommand)>(GetProcAddress(module, "guide_usb_sendcommand"));
        openstream    = reinterpret_cast<decltype(openstream)>(GetProcAddress(module, "guide_usb_openstream"));
        closestream   = reinterpret_cast<decltype(closestream)>(GetProcAddress(module, "guide_usb_closestream"));
        exit          = reinterpret_cast<decltype(exit)>(GetProcAddress(module, "guide_usb_exit"));
        setpalette    = reinterpret_cast<decltype(setpalette)>(GetProcAddress(module, "guide_usb_setpalette"));
        libraryPath = path;
        return valid();
    }

    bool valid() const
    {
        return module && initial && getserialdata && sendcommand
               && openstream && closestream && exit;
    }

    void unload()
    {
        if (module) {
            FreeLibrary(module);
            module = nullptr;
        }
        initial = nullptr;
        getserialdata = nullptr;
        sendcommand = nullptr;
        openstream = nullptr;
        closestream = nullptr;
        exit = nullptr;
        setpalette = nullptr;
    }
};

// 进程级单例：所有 worker 共享同一份函数表与 SDK 会话。加载后常驻到进程
// 退出，不提供卸载接口（原因见文件顶部说明）。
inline Api &sharedApi()
{
    static Api api;
    return api;
}

} // namespace ircam
