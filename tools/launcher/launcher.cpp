// 发布包启动器。
//
// 为什么需要它：Windows 的加载器只会按「exe 所在目录 → 系统目录 → 当前目录
// → PATH」的顺序去找静态导入的 DLL，子目录不会自动被搜索。所以一旦把 DLL
// 按类别放进 bin/ 和 libs/*/，主程序直接启动就会缺依赖。MinGW 不支持
// delay-load（无法让主程序自己在 main 之后再解析依赖），因此只有一条不改
// 链接方式的路：由这个极小的启动器先把这些目录注入 PATH，再用 CreateProcess
// 拉起 bin/RadarSystemLiteCore.exe —— 子进程继承环境，依赖就能解析。
//
// 它同时负责：把工作目录设到包根、用 RADAR_APP_ROOT 告诉主程序包根在哪
// （日志、captures/、commond_official.txt 都该落在包根而不是 bin/ 里），
// 并原样透传命令行参数与退出码（--selftest 要用）。
//
// 有意不链接 Qt，并静态链接 gcc/stdc++：这样启动器自身只依赖系统 DLL，
// 在 PATH 还没生效之前就能跑起来。
#include <windows.h>

#include <string>
#include <vector>

namespace {

// bin/ 一定在（主程序与 Qt 模块）。libs/ 下的分类目录不写死，运行时枚举 ——
// 这样发布包里增减分类（例如临时换成 FFmpeg 后端多一个 libs/ffmpeg）不用改
// 启动器，只要目录建在 libs/ 下就会被挂上 PATH。
const wchar_t *const kAlwaysDirs[] = {L"bin"};

std::wstring moduleDir()
{
    std::vector<wchar_t> buffer(MAX_PATH);
    for (;;) {
        const DWORD written = GetModuleFileNameW(nullptr, buffer.data(),
                                                 static_cast<DWORD>(buffer.size()));
        if (written == 0) {
            return std::wstring();
        }
        if (written < buffer.size()) {
            return std::wstring(buffer.data(), written);
        }
        buffer.resize(buffer.size() * 2);
    }
}

// 去掉路径末尾的文件名（也顺带吃掉结尾的反斜杠）
std::wstring parentDir(const std::wstring &path)
{
    const std::wstring::size_type cut = path.find_last_of(L"\\/");
    if (cut == std::wstring::npos) {
        return std::wstring();
    }
    return path.substr(0, cut);
}

std::wstring joinPath(const std::wstring &base, const wchar_t *relative)
{
    std::wstring out = base;
    if (!out.empty() && out.back() != L'\\' && out.back() != L'/') {
        out += L'\\';
    }
    out += relative;
    return out;
}

std::wstring currentPath()
{
    const DWORD need = GetEnvironmentVariableW(L"PATH", nullptr, 0);
    if (need == 0) {
        return std::wstring();
    }
    std::vector<wchar_t> buffer(need);
    const DWORD written = GetEnvironmentVariableW(L"PATH", buffer.data(), need);
    if (written == 0) {
        return std::wstring();
    }
    return std::wstring(buffer.data(), written);
}

// 把包内的 DLL 目录放到 PATH 最前面，其余保持原样
std::wstring prefixSearchPath(const std::wstring &root)
{
    std::wstring out;
    for (const wchar_t *relative : kAlwaysDirs) {
        out += joinPath(root, relative);
        out += L';';
    }

    // libs/* 逐个子目录挂上（不递归：分类目录都是扁平的）
    const std::wstring libsRoot = joinPath(root, L"libs");
    WIN32_FIND_DATAW entry{};
    const HANDLE found = FindFirstFileW(joinPath(libsRoot, L"*").c_str(), &entry);
    if (found != INVALID_HANDLE_VALUE) {
        do {
            if ((entry.dwFileAttributes & FILE_ATTRIBUTE_DIRECTORY) == 0) {
                continue;
            }
            if (entry.cFileName[0] == L'.') {
                continue; // "." 与 ".."
            }
            out += joinPath(libsRoot, entry.cFileName);
            out += L';';
        } while (FindNextFileW(found, &entry));
        FindClose(found);
    }

    out += currentPath();
    return out;
}

void reportFailure(const std::wstring &message)
{
    MessageBoxW(nullptr, message.c_str(), L"RadarSystemLite 启动失败",
                MB_OK | MB_ICONERROR);
}

} // namespace

// 入口用 WinMain（目标被链接成 GUI 子系统）：CUI 子系统的程序被双击时，系统
// 会先给它分配一个控制台窗口 —— 哪怕它接下来只做 CreateProcess 也会闪一个黑框。
// 命令行参数一律从 GetCommandLineW() 取原文，不经过 CRT 的 ANSI 解析，中文
// 路径才安全；lpCmdLine 本身不用。
int WINAPI WinMain(HINSTANCE, HINSTANCE, LPSTR, int)
{
    const std::wstring selfDir = parentDir(moduleDir());
    if (selfDir.empty()) {
        reportFailure(L"无法确定程序所在目录。");
        return 2;
    }

    const std::wstring target = joinPath(joinPath(selfDir, L"bin"),
                                         L"RadarSystemLiteCore.exe");
    if (GetFileAttributesW(target.c_str()) == INVALID_FILE_ATTRIBUTES) {
        reportFailure(L"找不到主程序：\n" + target +
                      L"\n\n请确认解压完整，bin 目录不能单独移动。");
        return 2;
    }

    // 环境必须先于 CreateProcess 设置：子进程会完整继承一份副本
    const std::wstring searchPath = prefixSearchPath(selfDir);
    SetEnvironmentVariableW(L"PATH", searchPath.c_str());
    SetEnvironmentVariableW(L"RADAR_APP_ROOT", selfDir.c_str());
    SetCurrentDirectoryW(selfDir.c_str());

    // 命令行原样转交：wWinMain 拿到的 lpCmdLine 本身就是去掉程序名后的原文
    std::wstring commandLine = L'"' + target + L'"';
    const wchar_t *extra = GetCommandLineW();
    if (extra != nullptr) {
        // 跳过 argv[0]（可能带引号），把剩余部分整段接上
        if (*extra == L'"') {
            ++extra;
            while (*extra != L'\0' && *extra != L'"') {
                ++extra;
            }
            if (*extra == L'"') {
                ++extra;
            }
        } else {
            while (*extra != L'\0' && *extra != L' ' && *extra != L'\t') {
                ++extra;
            }
        }
        while (*extra == L' ' || *extra == L'\t') {
            ++extra;
        }
        if (*extra != L'\0') {
            commandLine += L' ';
            commandLine += extra;
        }
    }

    STARTUPINFOW startup{};
    startup.cb = sizeof(startup);
    PROCESS_INFORMATION process{};

    std::vector<wchar_t> mutableCommand(commandLine.begin(), commandLine.end());
    mutableCommand.push_back(L'\0');

    if (!CreateProcessW(target.c_str(), mutableCommand.data(), nullptr, nullptr, TRUE,
                        0, nullptr, selfDir.c_str(), &startup, &process)) {
        reportFailure(L"无法启动主程序：\n" + target +
                      L"\n\n系统错误码 " + std::to_wstring(GetLastError()));
        return 2;
    }

    // 等它结束再退出：命令行用 --selftest 时既要看到输出，也要拿到真实退出码
    WaitForSingleObject(process.hProcess, INFINITE);
    DWORD exitCode = 0;
    GetExitCodeProcess(process.hProcess, &exitCode);
    CloseHandle(process.hThread);
    CloseHandle(process.hProcess);
    return static_cast<int>(exitCode);
}
