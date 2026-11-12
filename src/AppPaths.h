#pragma once

#include <QCoreApplication>
#include <QString>

#ifdef Q_OS_WIN
#  ifndef WIN32_LEAN_AND_MEAN
#    define WIN32_LEAN_AND_MEAN
#  endif
#  ifndef NOMINMAX
#    define NOMINMAX
#  endif
#  include <windows.h>
#endif

// 发布包里 exe 被放在 bin/ 下、DLL 按类别放在 libs/ 下，根目录只有一个启动器。
// 日志、captures/、commond_official.txt 这些「用户要看得见、要拿得走」的东西
// 必须落在包根，而不是 bin/ 里，所以不能直接用 applicationDirPath()。
//
// 启动器会把包根写进 RADAR_APP_ROOT；直接运行 bin/ 下的主程序时该变量不存在，
// 退回 exe 所在目录 —— 源码目录里直接构建运行（build/RadarSystemLite.exe）走的
// 就是这个分支，行为与改动前一致。
namespace AppPaths {

inline QString rootDir()
{
#ifdef Q_OS_WIN
    // 环境变量在 Windows 上是 UTF-16 存的，用宽字符 API 读，中文路径才不会乱码
    wchar_t buffer[MAX_PATH * 4];
    const DWORD written = GetEnvironmentVariableW(L"RADAR_APP_ROOT", buffer,
                                                 static_cast<DWORD>(MAX_PATH * 4));
    if (written > 0 && written < MAX_PATH * 4) {
        return QString::fromWCharArray(buffer, static_cast<int>(written));
    }
#endif
    return QCoreApplication::applicationDirPath();
}

} // namespace AppPaths
