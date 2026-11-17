// 红外热像会话探针：在**同一进程内**反复开流/关流，取证「关一次后开不了」。
// 真机实测结论（2026-11-17）：该 SDK 每进程只能 initial 一次；closestream
// 后会话不可恢复；DLL 重载会让内部状态损坏。因此主程序改为会话长驻 +
// 逻辑关闭，本探针用于复现/取证各种失败路径，不是主程序策略的说明。
//   keep   ：只 initial 一次、只 closestream（第 2 轮 getserialdata=-1）
//   cycle  ：每轮 initial ... closestream -> exit（第 2 轮 initial=0）
//   ignore ：initial=0 也继续（会在 getserialdata 处崩）
//   soft   ：只 initial 一次、每轮 exit（openstream=0 但无帧）
//   wait3  ：exit 后多等 3 秒（第 2 轮仍 initial=0）
//   reinit ：不 exit 但每轮 initial（第 2 轮 initial=0）
// 用法：ir_probe_reopen.exe [mode] [每轮秒数] [轮数]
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

    // cycle/ignore/wait3：每轮都尝试 initial；soft：只在第一轮 initial。
    // ignore：initial 返回 0 也继续走（探测「0 是否表示已初始化」）。
    // wait3：exit 后多等 3 秒再进下一轮（探测是否需要更长收尾）。
    const bool cycle  = std::strcmp(mode, "cycle") == 0;
    const bool ignore = std::strcmp(mode, "ignore") == 0;
    const bool soft   = std::strcmp(mode, "soft") == 0;
    const bool wait3  = std::strcmp(mode, "wait3") == 0;
    // reinit：不 exit，但每轮都重新调 initial（探测 initial 是否可重复调用）
    const bool reinit = std::strcmp(mode, "reinit") == 0;
    const bool doExit = cycle || ignore || soft || wait3;
    const bool doInitEvery = cycle || ignore || wait3 || reinit;
    bool everInited = false;
    for (int r = 1; r <= rounds; ++r) {
        if (doInitEvery || !everInited) {
            int ir = init();
            std::printf("R%d initial=%d\n", r, ir);
            if (ir <= 0 && !ignore) {
                std::printf("R%d INIT_FAIL: initial 返回 0（真机上 exit 后复现）；"
                            "停止本模式探测\n", r);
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
        if (doExit) {
            int xr = ex();
            std::printf("R%d exit=%d\n", r, xr);
        }
        if (wait3) {
            std::printf("R%d wait 3000ms after exit\n", r);
            Sleep(3000);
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
