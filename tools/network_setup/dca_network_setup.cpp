// DCA1000 网口配置小工具。
//
// 背景：上位机程序把数据网卡写死为 192.168.33.30/24（DCA1000 出厂地址
// 192.168.33.180）。换一台电脑时手工改 IP 很容易漏，所以单独做这个工具：
//   · 双击运行：列出所有网卡，选中接 DCA 的那块，一键设为 192.168.33.30/24；
//   · 启动时若不是管理员，自动用 runas 重启（主程序本身不需要管理员权限）；
//   · --list 只读枚举网卡，供脚本/验收使用，不改任何设置；
//   · --set "网卡名" 命令行设置，便于验证参数解析。
//
// 纯 Win32，不链接 Qt，静态链接 gcc/stdc++：拷到任何 Windows x64 机器可直接跑。
// 设置会**替换**所选网卡的原 IPv4 地址，只允许用在直连 DCA 的专用网卡上。

// winsock2.h 必须先于 windows.h，否则 MinGW 头会冲突（套用旧 windows.h 里的 winsock 1 定义）
#include <winsock2.h>
#include <windows.h>
#include <ws2tcpip.h>
#include <iphlpapi.h>
#include <ipifcons.h>
#include <shellapi.h>

#include <clocale>
#include <cstdio>
#include <cstring>
#include <string>
#include <vector>

namespace
{
const wchar_t kLocalIp[] = L"192.168.33.30";
const wchar_t kMask[] = L"255.255.255.0";

// 源码按 UTF-8 保存，Win32 控件要 UTF-16；统一走这个函数，避开 MinGW
// 对宽字符串字面量的执行字符集差异。
std::wstring W(const char *utf8)
{
    const int need = MultiByteToWideChar(CP_UTF8, 0, utf8, -1, nullptr, 0);
    if (need <= 0) {
        return std::wstring();
    }
    std::wstring out(static_cast<size_t>(need - 1), L'\0');
    MultiByteToWideChar(CP_UTF8, 0, utf8, -1, out.data(), need);
    return out;
}

struct Adapter
{
    std::wstring name;
    std::wstring ip;
};

std::vector<Adapter> enumerateAdapters()
{
    const ULONG flags = GAA_FLAG_SKIP_ANYCAST | GAA_FLAG_SKIP_MULTICAST
                        | GAA_FLAG_SKIP_DNS_SERVER;
    ULONG size = 0;
    if (GetAdaptersAddresses(AF_INET, flags, nullptr, nullptr, &size)
        != ERROR_BUFFER_OVERFLOW) {
        return {};
    }
    std::vector<unsigned char> buffer(size);
    auto *first = reinterpret_cast<IP_ADAPTER_ADDRESSES *>(buffer.data());
    if (GetAdaptersAddresses(AF_INET, flags, nullptr, first, &size) != NO_ERROR) {
        return {};
    }

    std::vector<Adapter> out;
    for (auto *a = first; a != nullptr; a = a->Next) {
        if (a->IfType == IF_TYPE_SOFTWARE_LOOPBACK) {
            continue;
        }
        Adapter item;
        item.name = a->FriendlyName != nullptr ? a->FriendlyName : L"";
        for (auto *u = a->FirstUnicastAddress; u != nullptr; u = u->Next) {
            auto *sin = reinterpret_cast<sockaddr_in *>(u->Address.lpSockaddr);
            if (sin == nullptr || sin->sin_family != AF_INET) {
                continue;
            }
            char ip[INET_ADDRSTRLEN] = {0};
            if (InetNtopA(AF_INET, &sin->sin_addr, ip, sizeof(ip)) != nullptr) {
                item.ip.assign(ip, ip + std::strlen(ip));
            }
            break;
        }
        out.push_back(item);
    }
    return out;
}

bool isAdmin()
{
    SID_IDENTIFIER_AUTHORITY ntAuthority = SECURITY_NT_AUTHORITY;
    PSID admins = nullptr;
    if (!AllocateAndInitializeSid(&ntAuthority, 2, SECURITY_BUILTIN_DOMAIN_RID,
                                  DOMAIN_ALIAS_RID_ADMINS, 0, 0, 0, 0, 0, 0,
                                  &admins)) {
        return false;
    }
    BOOL member = FALSE;
    CheckTokenMembership(nullptr, admins, &member);
    FreeSid(admins);
    return member == TRUE;
}

bool relaunchAsAdmin(const std::wstring &arguments)
{
    wchar_t exe[MAX_PATH] = {0};
    const DWORD n = GetModuleFileNameW(nullptr, exe, MAX_PATH);
    SHELLEXECUTEINFOW info{};
    info.cbSize = sizeof(info);
    info.lpVerb = L"runas";
    info.lpFile = exe;
    info.lpParameters = arguments.c_str();
    info.nShow = SW_SHOW;
    if (n == 0 || !ShellExecuteExW(&info)) {
        MessageBoxW(nullptr,
                    W("自动提权失败。请右键本程序，选“以管理员身份运行”。").c_str(),
                    W("需要管理员权限").c_str(), MB_OK | MB_ICONWARNING);
        return false;
    }
    return true;
}

bool setStaticIp(const std::wstring &name, std::wstring *error)
{
    wchar_t systemDir[MAX_PATH] = {0};
    const UINT dirLen = GetSystemDirectoryW(systemDir, MAX_PATH);
    const std::wstring netsh = std::wstring(systemDir, dirLen) + L"\\netsh.exe";
    const std::wstring args = L"interface ipv4 set address name=\"" + name
                              + L"\" static " + kLocalIp + L" " + kMask;
    const std::wstring commandLine = L"\"" + netsh + L"\" " + args;
    std::vector<wchar_t> mutableCommand(commandLine.begin(), commandLine.end());
    mutableCommand.push_back(L'\0');

    STARTUPINFOW startup{};
    startup.cb = sizeof(startup);
    PROCESS_INFORMATION process{};
    if (!CreateProcessW(netsh.c_str(), mutableCommand.data(), nullptr, nullptr,
                        FALSE, CREATE_NO_WINDOW, nullptr, nullptr, &startup,
                        &process)) {
        if (error) {
            *error = W("无法启动 netsh.exe，错误码 ")
                     + std::to_wstring(GetLastError());
        }
        return false;
    }
    WaitForSingleObject(process.hProcess, INFINITE);
    DWORD exitCode = 0;
    GetExitCodeProcess(process.hProcess, &exitCode);
    CloseHandle(process.hThread);
    CloseHandle(process.hProcess);
    if (exitCode != 0) {
        if (error) {
            *error = W("netsh 设置失败，返回码 ") + std::to_wstring(exitCode);
        }
        return false;
    }
    return true;
}

const int kList = 1001;
const int kRefresh = 1002;
const int kApply = 1003;
const int kClose = 1004;
const int kStatus = 1005;

std::vector<Adapter> g_adapters;
HWND g_list = nullptr;
HWND g_status = nullptr;

void refreshList()
{
    g_adapters = enumerateAdapters();
    SendMessageW(g_list, LB_RESETCONTENT, 0, 0);
    for (const Adapter &a : g_adapters) {
        std::wstring line = a.name + L"  ["
                            + (a.ip.empty() ? W("无 IPv4") : a.ip) + L"]";
        SendMessageW(g_list, LB_ADDSTRING, 0,
                     reinterpret_cast<LPARAM>(line.c_str()));
    }
    SetWindowTextW(g_status,
                   (std::to_wstring(g_adapters.size()) + W(" 块网卡；目标 ")
                    + kLocalIp + L" / " + kMask).c_str());
}

void applySelected(HWND hwnd)
{
    const int sel = static_cast<int>(SendMessageW(g_list, LB_GETCURSEL, 0, 0));
    if (sel == LB_ERR || sel >= static_cast<int>(g_adapters.size())) {
        MessageBoxW(hwnd, W("请先在列表里选中接 DCA 的网卡。").c_str(),
                    W("未选择网卡").c_str(), MB_OK | MB_ICONWARNING);
        return;
    }
    const std::wstring name = g_adapters[static_cast<size_t>(sel)].name;
    if (!isAdmin()) {
        relaunchAsAdmin(L"--set \"" + name + L"\" --elevated");
        return;
    }
    std::wstring error;
    const bool ok = setStaticIp(name, &error);
    if (ok) {
        MessageBoxW(hwnd,
                    (W("已把所选网卡设为 ") + kLocalIp + W("，掩码 ")
                     + kMask + L"。\n\nDCA1000 地址是 192.168.33.180；"
                     L"它屏蔽 ICMP，ping 不通是正常的。")
                        .c_str(),
                    W("设置成功").c_str(), MB_OK | MB_ICONINFORMATION);
    } else {
        MessageBoxW(hwnd, error.c_str(), W("设置失败").c_str(),
                    MB_OK | MB_ICONERROR);
    }
    refreshList();
}

LRESULT CALLBACK windowProc(HWND hwnd, UINT msg, WPARAM wparam, LPARAM lparam)
{
    switch (msg) {
    case WM_CREATE: {
        const HINSTANCE inst = GetModuleHandleW(nullptr);
        CreateWindowExW(0, L"STATIC",
                        W("选中直连 DCA1000 的网卡，点下面的按钮。\n"
                          "这会把该网卡的原 IPv4 地址替换为 192.168.33.30/24，"
                          "不要选正在上网的网卡。").c_str(),
                        WS_CHILD | WS_VISIBLE, 16, 14, 488, 46, hwnd, nullptr,
                        inst, nullptr);
        g_list = CreateWindowExW(WS_EX_CLIENTEDGE, L"LISTBOX", nullptr,
                                 WS_CHILD | WS_VISIBLE | WS_VSCROLL
                                     | LBS_NOTIFY | LBS_HASSTRINGS,
                                 16, 68, 488, 128, hwnd,
                                 reinterpret_cast<HMENU>(kList), inst, nullptr);
        CreateWindowExW(0, L"BUTTON", W("刷新").c_str(),
                        WS_CHILD | WS_VISIBLE | BS_PUSHBUTTON, 16, 212, 92, 30,
                        hwnd, reinterpret_cast<HMENU>(kRefresh), inst, nullptr);
        CreateWindowExW(0, L"BUTTON",
                        W("设为 192.168.33.30 / 24").c_str(),
                        WS_CHILD | WS_VISIBLE | BS_PUSHBUTTON, 120, 212, 244,
                        30, hwnd, reinterpret_cast<HMENU>(kApply), inst,
                        nullptr);
        CreateWindowExW(0, L"BUTTON", W("关闭").c_str(),
                        WS_CHILD | WS_VISIBLE | BS_PUSHBUTTON, 412, 212, 92,
                        30, hwnd, reinterpret_cast<HMENU>(kClose), inst,
                        nullptr);
        g_status = CreateWindowExW(0, L"STATIC", L"",
                                   WS_CHILD | WS_VISIBLE, 16, 254, 488, 20,
                                   hwnd, reinterpret_cast<HMENU>(kStatus), inst,
                                   nullptr);
        refreshList();
        return 0;
    }
    case WM_COMMAND:
        switch (LOWORD(wparam)) {
        case kRefresh:
            refreshList();
            return 0;
        case kApply:
            applySelected(hwnd);
            return 0;
        case kClose:
            DestroyWindow(hwnd);
            return 0;
        default:
            break;
        }
        break;
    case WM_DESTROY:
        PostQuitMessage(0);
        return 0;
    default:
        break;
    }
    return DefWindowProcW(hwnd, msg, wparam, lparam);
}

int printList()
{
    const auto adapters = enumerateAdapters();
    fwprintf(stdout, L"找到 %zu 块网卡：\n", adapters.size());
    for (size_t i = 0; i < adapters.size(); ++i) {
        // 宽字符流里 %s 等的是窄字符串，宽串必须写 %ls；写成 %s 会把
        // L"192.168.33.30" 当成窄串读成 "1"（第二个字节就是 0）。
        fwprintf(stdout, L"%zu | %ls | %ls\n", i + 1, adapters[i].name.c_str(),
                 adapters[i].ip.empty() ? L"无 IPv4" : adapters[i].ip.c_str());
    }
    fwprintf(stdout, L"目标地址：%ls / %ls（DCA1000 = 192.168.33.180）\n",
             kLocalIp, kMask);
    return 0;
}

int runGui()
{
    WNDCLASSW wc{};
    wc.lpfnWndProc = windowProc;
    wc.hInstance = GetModuleHandleW(nullptr);
    wc.lpszClassName = L"DcaNetworkSetup";
    // MinGW 的 IDC_ARROW 是 MAKEINTRESOURCEA(32512)；低 16 位与宽版相同，
    // 直接把句柄值转成 LPCWSTR 即可（MAKEINTRESOURCEW 套在 LPSTR 上会编译失败）。
    wc.hCursor = LoadCursorW(nullptr, reinterpret_cast<LPCWSTR>(IDC_ARROW));
    wc.hbrBackground = reinterpret_cast<HBRUSH>(COLOR_WINDOW + 1);
    if (!RegisterClassW(&wc) && GetLastError() != ERROR_CLASS_ALREADY_EXISTS) {
        MessageBoxW(nullptr, W("注册窗口类失败。").c_str(),
                    W("DCA 网口配置").c_str(), MB_OK | MB_ICONERROR);
        return 2;
    }
    const HWND hwnd = CreateWindowExW(
        0, wc.lpszClassName, W("DCA1000 网口配置 — 192.168.33.30/24").c_str(),
        WS_OVERLAPPEDWINDOW | WS_VISIBLE, CW_USEDEFAULT, CW_USEDEFAULT, 540,
        330, nullptr, nullptr, wc.hInstance, nullptr);
    if (hwnd == nullptr) {
        MessageBoxW(nullptr, W("创建窗口失败。").c_str(),
                    W("DCA 网口配置").c_str(), MB_OK | MB_ICONERROR);
        return 2;
    }
    MSG msg{};
    while (GetMessageW(&msg, nullptr, 0, 0) > 0) {
        TranslateMessage(&msg);
        DispatchMessageW(&msg);
    }
    return 0;
}
} // namespace

int WINAPI WinMain(HINSTANCE, HINSTANCE, LPSTR, int)
{
    std::setlocale(LC_ALL, "");

    int argc = 0;
    LPWSTR *rawArgs = CommandLineToArgvW(GetCommandLineW(), &argc);
    std::vector<std::wstring> args;
    if (rawArgs != nullptr) {
        for (int i = 1; i < argc; ++i) {
            args.emplace_back(rawArgs[i]);
        }
        LocalFree(rawArgs);
    }
    bool elevated = false;
    for (const std::wstring &a : args) {
        if (a == L"--elevated") {
            elevated = true;
        }
    }

    if (!args.empty() && args[0] == L"--list") {
        return printList();
    }
    if (!args.empty() && args[0] == L"--help") {
        fwprintf(stdout,
                 L"用法：\n"
                 L"  DcaNetworkSetup.exe            图形界面（自动申请管理员权限）\n"
                 L"  DcaNetworkSetup.exe --list     只列出网卡，不修改设置\n"
                 L"  DcaNetworkSetup.exe --set \"网卡名\"  命令行设置 192.168.33.30/24\n");
        return 0;
    }
    if (args.size() >= 2 && args[0] == L"--set") {
        const std::wstring name = args[1];
        if (!isAdmin() && !elevated) {
            relaunchAsAdmin(L"--set \"" + name + L"\" --elevated");
            return 0;
        }
        if (!isAdmin()) {
            fwprintf(stderr, L"未获得管理员权限，无法修改 IP。\n");
            return 1;
        }
        std::wstring error;
        if (!setStaticIp(name, &error)) {
            fwprintf(stderr, L"%ls\n", error.c_str());
            return 1;
        }
        fwprintf(stdout, L"已把「%ls」设为 %ls / %ls。\n", name.c_str(),
                 kLocalIp, kMask);
        return 0;
    }

    if (!isAdmin() && !elevated) {
        if (relaunchAsAdmin(L"--elevated")) {
            return 0;
        }
        MessageBoxW(nullptr,
                    W("未获得管理员权限：可以查看网卡，点“设置”时会再试一次。")
                        .c_str(),
                    W("DCA 网口配置").c_str(), MB_OK | MB_ICONWARNING);
    }
    return runGui();
}
