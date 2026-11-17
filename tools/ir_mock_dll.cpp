// 红外 SDK 仿真 DLL：仅用于验证会话周期（不依赖真机）。
// 模拟手册 §4 的语义：closestream 之后若没有 exit，则下一次 openstream 失败
// ——这正是现场「关闭一次后无法再次开启」的现象。
// 编译（MSYS2 UCRT64）：
//   g++ -shared -O2 -o GuideUSB2LiveStream.dll ir_mock_dll.cpp -static-libgcc -static-libstdc++
// 与 tools/ir_probe_reopen.cpp 配合：
//   ir_probe_reopen.exe keep  1 3   -> 第 2 轮起 openstream=-1（复现故障）
//   ir_probe_reopen.exe cycle 1 3   -> 每轮都出帧（修复后策略）
#include <windows.h>
#include <atomic>

struct DevInfo { int width, height, video_mode; };
struct FrameData {
    int w, h;
    unsigned char *rgb; int rgbLen;
    short *src; int srcLen;
    short *yuv; int yuvLen;
    short *param; int paramLen;
};
struct SerialData { unsigned char *data; int len; };

using FrameCb = int(__stdcall *)(FrameData *);
using SerialCb = int(__stdcall *)(SerialData *);

namespace {
std::atomic<bool> g_inited{false};
std::atomic<bool> g_needExit{false};
std::atomic<bool> g_streaming{false};
std::atomic<long> g_stop{0};
FrameCb g_frameCb = nullptr;
HANDLE g_thread = nullptr;
short g_pixels[256 * 192];

DWORD WINAPI frameThread(LPVOID)
{
    FrameData fd;
    while (!g_stop.load()) {
        if (g_frameCb && g_streaming.load()) {
            fd.w = 256; fd.h = 192;
            fd.src = g_pixels; fd.srcLen = 256 * 192;
            g_frameCb(&fd);
        }
        Sleep(30);
    }
    return 0;
}
} // namespace

extern "C" {

__declspec(dllexport) int guide_usb_initial()
{
    g_inited.store(true);
    g_needExit.store(false);
    return 1;
}

__declspec(dllexport) int guide_usb_getserialdata(int, SerialCb)
{
    return g_inited.load() ? 0 : -1;
}

__declspec(dllexport) int guide_usb_sendcommand(char *, int)
{
    return g_inited.load() ? 0 : -1;
}

__declspec(dllexport) int guide_usb_openstream(DevInfo *, FrameCb f, int(__stdcall *)(int))
{
    // 关键仿真：上一轮 closestream 之后没有 exit，本轮开流直接失败
    if (!g_inited.load() || g_needExit.load()) {
        return -1;
    }
    g_frameCb = f;
    g_stop.store(0);
    g_streaming.store(true);
    g_thread = CreateThread(nullptr, 0, frameThread, nullptr, 0, nullptr);
    return 0;
}

__declspec(dllexport) int guide_usb_closestream()
{
    g_streaming.store(false);
    g_stop.store(1);
    if (g_thread) {
        WaitForSingleObject(g_thread, 1000);
        CloseHandle(g_thread);
        g_thread = nullptr;
    }
    g_needExit.store(true);
    return 0;
}

__declspec(dllexport) int guide_usb_exit()
{
    g_streaming.store(false);
    g_frameCb = nullptr;
    g_needExit.store(false);
    g_inited.store(false);
    return 0;
}

} // extern "C"
