// 红外热像二次开启探针：在**同一进程内**反复 开流->关流->再开流，
// 对比两种会话策略，定位「关闭一次后再次开启失败」。
//   mode=keep (默认)：initial 只做一次，每轮 closestream，不 exit（当前主程序策略）
//   mode=cycle        ：每轮 initial ... closestream -> exit（手册完整时序）
// 用法：ir_probe_reopen.exe [mode] [每轮秒数] [轮数]
// 输出每轮 openstream 返回码、帧数、状态回调，以及是否发生崩溃。
#include <windows.h>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>

typedef unsigned char BYTE;
enum { GuideRaw = 2 };
struct DevInfo { int width, height, video_mode; };
struct FrameData {
    int w, h; BYTE *rgb; int rgbLen; short *src; int srcLen;
    short *yuv; int yuvLen; short *param; int paramLen;
};
struct SerialData { BYTE *data; int len; };

typedef int (__stdcall *FrameCb)(FrameData *);
typedef int (__stdcall *StatusCb)(int);
typedef int (__stdcall *SerialCb)(SerialData *);
typedef int (*fn_init)();
typedef int (*fn_serial)(int, SerialCb);
typedef int (*fn_cmd)(char *, int);
typedef int (*fn_open)(DevInfo *, FrameCb, StatusCb);
typedef int (*fn_close)();
typedef int (*fn_exit)();

static volatile long g_frames = 0;
static volatile long g_lastStatus = 0;
static int __stdcall onFrame(FrameData *f)
{
    if (f && f->src && f->srcLen > 0) {
        ++g_frames;
    }
    return 0;
}
static int __stdcall onStatus(int s) { g_lastStatus = s; return 0; }
static int __stdcall onSerial(SerialData *) { return 0; }

static void resetCounters() { g_frames = 0; g_lastStatus = 0; }

static void loadDllDir(const char *dll, char *dir, size_t cap)
{
    std::strncpy(dir, dll, cap - 1);
    dir[cap - 1] = 0;
    char *slash = std::strrchr(dir, '/');
    if (!slash) slash = std::strrchr(dir, '\\');
    if (slash) *slash = 0;
}

int main(int argc, char **argv)
{
    setbuf(stdout, nullptr);   // 崩溃时也能看到已打印的进度
    const char *mode = (argc > 1) ? argv[1] : "keep";
    const int seconds = (argc > 2) ? std::atoi(argv[2]) : 2;
    const int rounds = (argc > 3) ? std::atoi(argv[3]) : 3;
    int failRounds = 0;

    // DLL 取程序同目录（发布包 bin/），与真实运行环境一致
    char exeDir[MAX_PATH] = {0};
    GetModuleFileNameA(nullptr, exeDir, sizeof(exeDir));
    char *slash = std::strrchr(exeDir, '\\');
    if (slash) *(slash + 1) = 0;
    char dllPath[MAX_PATH];
    std::snprintf(dllPath, sizeof(dllPath), "%sGuideUSB2LiveStream.dll", exeDir);

    char dir[MAX_PATH];
    loadDllDir(dllPath, dir, sizeof(dir));
    SetDllDirectoryA(dir);

    HMODULE h = LoadLibraryA(dllPath);
    if (!h) {
        std::printf("LOAD_FAIL err=%lu path=%s\n", GetLastError(), dllPath);
        return 1;
    }
    std::printf("LOAD_OK %s mode=%s rounds=%d\n", dllPath, mode, rounds);

    auto init = reinterpret_cast<fn_init>(GetProcAddress(h, "guide_usb_initial"));
    auto ser  = reinterpret_cast<fn_serial>(GetProcAddress(h, "guide_usb_getserialdata"));
    auto cmd  = reinterpret_cast<fn_cmd>(GetProcAddress(h, "guide_usb_sendcommand"));
    auto open = reinterpret_cast<fn_open>(GetProcAddress(h, "guide_usb_openstream"));
    auto cls  = reinterpret_cast<fn_close>(GetProcAddress(h, "guide_usb_closestream"));
    auto ex   = reinterpret_cast<fn_exit>(GetProcAddress(h, "guide_usb_exit"));
    if (!init || !ser || !cmd || !open || !cls || !ex) {
        std::printf("MISSING_EXPORT\n");
        return 2;
    }

    unsigned char shutter[12] = {0x55,0xAA,0x07,0x02,0x01,0x08,0,0,0,0x01,0x0D,0xF0};
    unsigned char rawCmd[12]  = {0x55,0xAA,0x07,0x02,0x01,0x03,0,0,0,0x02,0x05,0xF0};
    unsigned char query[12]   = {0x55,0xAA,0x07,0x02,0x01,0x80,0,0,0,0x00,0x84,0xF0};

    const bool cycle = std::strcmp(mode, "cycle") == 0;
    bool everInited = false;
    for (int r = 1; r <= rounds; ++r) {
        if (cycle || !everInited) {
            int ir = init();
            std::printf("R%d initial=%d\n", r, ir);
            if (ir <= 0) {
                std::printf("R%d INIT_FAIL: SDK 未初始化（设备未连接或驱动异常），"
                            "不再调用 sendcommand（无设备时它会崩）\n", r);
                return 3;
            }
            everInited = true;
        }
        int sr = ser(1, onSerial);
        std::printf("R%d getserialdata=%d\n", r, sr);
        if (sr < 0) {
            std::printf("R%d SERIAL_FAIL: 设备未就绪，停止探测\n", r);
            return 3;
        }
        std::printf("R%d cmd shutter=%d raw=%d query=%d\n", r,
                    cmd((char *)shutter, 12), cmd((char *)rawCmd, 12), cmd((char *)query, 12));

        DevInfo info = {256, 192, GuideRaw};
        resetCounters();
        int rr = open(&info, onFrame, onStatus);
        std::printf("R%d openstream=%d\n", r, rr);
        cmd((char *)query, 12);
        Sleep(seconds * 1000);
        std::printf("R%d frames=%ld status=%ld\n", r, g_frames, g_lastStatus);
        if (g_frames <= 0) {
            ++failRounds;
        }
        std::fflush(stdout);

        int cr = cls();
        std::printf("R%d closestream=%d\n", r, cr);
        Sleep(500);   // 与主程序一致的收尾等待
        if (cycle) {
            int xr = ex();
            std::printf("R%d exit=%d\n", r, xr);
        }
        std::fflush(stdout);
    }

    // 这里故意不 FreeLibrary：验证的是会话能否重开，不是卸载崩溃；
    // 卸载与否是另一个独立问题（主程序已改为常驻）。
    std::printf("RESULT: %s (%d/%d rounds have frames, mode=%s)\n",
                failRounds ? "FAIL" : "PASS", rounds - failRounds, rounds, mode);
    std::printf("DONE (DLL kept resident)\n");
    return failRounds ? 4 : 0;
}
