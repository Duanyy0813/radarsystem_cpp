// 红外 SDK「卸载后重新加载」验证：确认 DLL 重载能否重置一次性会话。
// 上次闪退是 closestream 后只等 250ms 就 FreeLibrary；本探针留足等待时间，
// 看是否既不再崩溃、又能让第二轮 initial 成功。
// 用法：ir_probe_reload.exe [exit后等待毫秒] [每轮采集秒数]
#include <windows.h>
#include <cstdio>
#include <cstdlib>
#include <cstring>

typedef unsigned char BYTE;
enum { GuideRaw = 2 };
struct DevInfo { int width, height, video_mode; };
struct FrameData {
    int w, h; BYTE *rgb; int rgbLen; short *src; int srcLen;
    short *yuv; int yuvLen; short *param; int paramLen;
};
struct SerialData { BYTE *data; int len; };
using FrameCb = int(__stdcall *)(FrameData *);
using StatusCb = int(__stdcall *)(int);
using SerialCb = int(__stdcall *)(SerialData *);
using fn_init = int (*)();
using fn_serial = int (*)(int, SerialCb);
using fn_cmd = int (*)(char *, int);
using fn_open = int (*)(DevInfo *, FrameCb, StatusCb);
using fn_close = int (*)();
using fn_exit = int (*)();

static volatile long g_frames = 0;
static int __stdcall onFrame(FrameData *f) { if (f && f->src) ++g_frames; return 0; }
static int __stdcall onStatus(int) { return 0; }
static int __stdcall onSerial(SerialData *) { return 0; }

int main(int argc, char **argv)
{
    setbuf(stdout, nullptr);
    const int waitMs = (argc > 1) ? std::atoi(argv[1]) : 3000;
    const int seconds = (argc > 2) ? std::atoi(argv[2]) : 2;

    char exeDir[MAX_PATH] = {0};
    GetModuleFileNameA(nullptr, exeDir, sizeof(exeDir));
    char *slash = std::strrchr(exeDir, '\\');
    if (slash) *(slash + 1) = 0;
    char dllPath[MAX_PATH];
    std::snprintf(dllPath, sizeof(dllPath), "%sGuideUSB2LiveStream.dll", exeDir);
    char dir[MAX_PATH];
    std::strncpy(dir, dllPath, sizeof(dir) - 1); dir[sizeof(dir) - 1] = 0;
    slash = std::strrchr(dir, '\\');
    if (slash) *slash = 0;
    SetDllDirectoryA(dir);

    unsigned char shutter[12] = {0x55,0xAA,0x07,0x02,0x01,0x08,0,0,0,0x01,0x0D,0xF0};
    unsigned char rawCmd[12]  = {0x55,0xAA,0x07,0x02,0x01,0x03,0,0,0,0x02,0x05,0xF0};
    unsigned char query[12]   = {0x55,0xAA,0x07,0x02,0x01,0x80,0,0,0,0x00,0x84,0xF0};

    for (int round = 1; round <= 2; ++round) {
        std::printf("R%d loading DLL...\n", round);
        HMODULE h = LoadLibraryA(dllPath);
        if (!h) { std::printf("R%d LOAD_FAIL err=%lu\n", round, GetLastError()); return 1; }
        auto init = reinterpret_cast<fn_init>(GetProcAddress(h, "guide_usb_initial"));
        auto ser  = reinterpret_cast<fn_serial>(GetProcAddress(h, "guide_usb_getserialdata"));
        auto cmd  = reinterpret_cast<fn_cmd>(GetProcAddress(h, "guide_usb_sendcommand"));
        auto open = reinterpret_cast<fn_open>(GetProcAddress(h, "guide_usb_openstream"));
        auto cls  = reinterpret_cast<fn_close>(GetProcAddress(h, "guide_usb_closestream"));
        auto ex   = reinterpret_cast<fn_exit>(GetProcAddress(h, "guide_usb_exit"));
        if (!init || !ser || !cmd || !open || !cls || !ex) {
            std::printf("R%d MISSING_EXPORT\n", round); return 2;
        }

        std::printf("R%d initial=%d\n", round, init());
        std::printf("R%d getserialdata=%d\n", round, ser(1, onSerial));
        cmd((char *)shutter, 12); Sleep(200);
        cmd((char *)rawCmd, 12);  Sleep(200);
        cmd((char *)query, 12);   Sleep(200);
        DevInfo info = {256, 192, GuideRaw};
        g_frames = 0;
        std::printf("R%d openstream=%d\n", round, open(&info, onFrame, onStatus));
        cmd((char *)query, 12);
        Sleep(seconds * 1000);
        std::printf("R%d frames=%ld\n", round, g_frames);
        std::printf("R%d closestream=%d\n", round, cls());
        Sleep(500);
        std::printf("R%d exit=%d\n", round, ex());
        std::printf("R%d wait %dms, then FreeLibrary...\n", round, waitMs);
        Sleep(waitMs);
        FreeLibrary(h);
        std::printf("R%d FreeLibrary done, no crash so far\n", round);
        if (round == 1) { Sleep(1000); }
    }
    std::printf("DONE\n");
    return 0;
}
