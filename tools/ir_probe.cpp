// 红外热像模组（GUIDE mini212 / Mars）SDK 探针：独立进程验证动态加载与出帧。
// 用法：ir_probe.exe [GuideUSB2LiveStream.dll 全路径] [采集秒数]
// 输出帧数、首帧尺寸、原始数据 min/max，并把首帧存成 raw.bin 与行倒序的 gray.pgm。
// 之所以做成独立进程：SDK 在「无设备仍开流 / 关流不等待」时会崩，隔离在主程序之外。
#include <windows.h>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <algorithm>
#include <vector>

typedef unsigned char BYTE;

enum { GuideRaw = 2 };
struct DevInfo { int width, height, video_mode; };
struct FrameData {
    int w, h;
    BYTE *rgb; int rgbLen;
    short *src; int srcLen;
    short *yuv; int yuvLen;
    short *param; int paramLen;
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
static int g_firstW = 0, g_firstH = 0, g_firstLen = 0;
static std::vector<short> g_first;
static volatile long g_connected = 0;

static int __stdcall onFrame(FrameData *f)
{
    if (g_frames == 0 && f->src && f->srcLen > 0) {
        g_firstW = f->w; g_firstH = f->h; g_firstLen = f->srcLen;
        g_first.assign(f->src, f->src + f->srcLen);
    }
    ++g_frames;
    return 0;
}
static int __stdcall onStatus(int s) { g_connected = s; std::printf("status=%d\n", s); return 0; }
static int __stdcall onSerial(SerialData *) { return 0; }

int main(int argc, char **argv)
{
    const char *dll = (argc > 1) ? argv[1]
        : "E:/IRC_HPE_System-v2/IRC_HPE_System-v2/IRC/GuideUSB2LiveStream.dll";
    const int seconds = (argc > 2) ? std::atoi(argv[2]) : 3;
    char dir[MAX_PATH];
    std::strncpy(dir, dll, sizeof(dir) - 1); dir[sizeof(dir) - 1] = 0;
    char *slash = std::strrchr(dir, '/');
    if (!slash) slash = std::strrchr(dir, '\\');
    if (slash) *slash = 0;
    SetDllDirectoryA(dir);  // 让 libusb0.dll 能被找到

    HMODULE h = LoadLibraryA(dll);
    if (!h) { std::printf("LOAD_FAIL err=%lu dir=%s\n", GetLastError(), dir); return 1; }
    std::printf("LOAD_OK %s\n", dll);

    auto init = reinterpret_cast<fn_init>(GetProcAddress(h, "guide_usb_initial"));
    auto ser  = reinterpret_cast<fn_serial>(GetProcAddress(h, "guide_usb_getserialdata"));
    auto cmd  = reinterpret_cast<fn_cmd>(GetProcAddress(h, "guide_usb_sendcommand"));
    auto open = reinterpret_cast<fn_open>(GetProcAddress(h, "guide_usb_openstream"));
    auto cls  = reinterpret_cast<fn_close>(GetProcAddress(h, "guide_usb_closestream"));
    auto ex   = reinterpret_cast<fn_exit>(GetProcAddress(h, "guide_usb_exit"));
    if (!init || !ser || !cmd || !open || !cls || !ex) {
        std::printf("MISSING_EXPORT init=%d ser=%d cmd=%d open=%d close=%d exit=%d\n",
                    !!init, !!ser, !!cmd, !!open, !!cls, !!ex);
        return 2;
    }

    unsigned char shutter[12] = {0x55,0xAA,0x07,0x02,0x01,0x08,0,0,0,0x01,0x0D,0xF0};
    unsigned char raw[12]     = {0x55,0xAA,0x07,0x02,0x01,0x03,0,0,0,0x02,0x05,0xF0};
    unsigned char query[12]   = {0x55,0xAA,0x07,0x02,0x01,0x80,0,0,0,0x00,0x84,0xF0};

    int r = init();
    std::printf("initial=%d\n", r);
    std::printf("getserialdata=%d\n", ser(1, onSerial));
    std::printf("cmd shutter=%d raw=%d query=%d\n",
                cmd((char *)shutter, 12), cmd((char *)raw, 12), cmd((char *)query, 12));

    DevInfo info = {256, 192, GuideRaw};
    r = open(&info, onFrame, onStatus);
    std::printf("openstream=%d\n", r);
    cmd((char *)query, 12);

    Sleep(seconds * 1000);
    std::printf("frames=%ld connected=%ld first=%dx%d len=%d\n",
                g_frames, g_connected, g_firstW, g_firstH, g_firstLen);

    if (!g_first.empty()) {
        short mn = *std::min_element(g_first.begin(), g_first.end());
        short mx = *std::max_element(g_first.begin(), g_first.end());
        std::printf("src min=%d max=%d\n", mn, mx);
        FILE *fp = std::fopen("ir_first.bin", "wb");
        if (fp) { std::fwrite(g_first.data(), 2, g_first.size(), fp); std::fclose(fp); }
        // 行倒序 + 1%/99% 拉伸成 8bit PGM，人工看方向
        std::vector<short> s = g_first;
        std::sort(s.begin(), s.end());
        int lo = s[s.size() / 100], hi = s[s.size() * 99 / 100];
        if (hi <= lo) hi = lo + 1;
        FILE *pg = std::fopen("ir_first.pgm", "wb");
        if (pg) {
            std::fprintf(pg, "P5\n%d %d\n255\n", g_firstW, g_firstH);
            std::vector<BYTE> row(g_firstW);
            for (int y = 0; y < g_firstH; ++y) {
                const short *src = g_first.data() + (g_firstH - 1 - y) * g_firstW;  // 行倒序
                for (int x = 0; x < g_firstW; ++x) {
                    int v = (int(src[x]) - lo) * 255 / (hi - lo);
                    row[x] = (BYTE)std::max(0, std::min(255, v));
                }
                std::fwrite(row.data(), 1, row.size(), pg);
            }
            std::fclose(pg);
        }
    }

    std::printf("closestream=%d\n", cls());
    Sleep(300);
    std::printf("exit=%d\n", ex());
    FreeLibrary(h);
    std::printf("DONE\n");
    return 0;
}
