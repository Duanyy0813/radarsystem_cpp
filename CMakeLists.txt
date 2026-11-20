cmake_minimum_required(VERSION 3.16)
project(RadarSystem LANGUAGES CXX)

if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_AUTOMOC ON)
set(CMAKE_AUTORCC ON)
set(CMAKE_AUTOUIC ON)

find_package(Qt6 REQUIRED COMPONENTS Widgets SerialPort Network Multimedia DataVisualization TextToSpeech)
find_package(PkgConfig REQUIRED)
pkg_check_modules(FFTW3 REQUIRED IMPORTED_TARGET fftw3)

add_executable(RadarSystem
    src/main.cpp
    src/MainWindow.h
    src/MainWindow.cpp
    src/SerialManager.h
    src/DataArrival.h
    src/SerialManager.cpp
    src/CommandSequencer.h
    src/CommandSequencer.cpp
    src/LogManager.h
    src/LogManager.cpp
    src/DataBuffer.h
    src/RadarParser.h
    src/RadarParser.cpp
    src/ParseWorker.h
    src/ParseWorker.cpp
    src/ProcessingWorker.h
    src/ProcessingWorker.cpp
    src/PointCloudTypes.h
    src/RadarPose.h
    src/RadarPose.cpp
    src/PointCloud3DView.h
    src/PointCloud3DView.cpp
    src/TcpPointCloudServer.h
    src/TcpPointCloudServer.cpp
    src/CameraSync.h
    src/CameraSync.cpp
    src/SessionAlign.h
    src/SessionAlign.cpp
    src/RecordingManager.h
    src/RecordingManager.cpp
    src/CountdownAnnouncer.h
    src/CountdownAnnouncer.cpp
)

configure_file(config/fastcfar.json ${CMAKE_BINARY_DIR}/fastcfar.json COPYONLY)
# 3D 点云显示的雷达安装位姿（位置 + 朝向）
configure_file(config/radar_pose.json ${CMAKE_BINARY_DIR}/radar_pose.json COPYONLY)
# 官方完整配置序列（含 #delay 时序标注），供 "Official Config" 一键加载
configure_file(commond/commond_official.txt ${CMAKE_BINARY_DIR}/commond_official.txt COPYONLY)

target_link_libraries(RadarSystem
    PRIVATE
        Qt6::Widgets
        Qt6::SerialPort
        Qt6::Network
        Qt6::Multimedia
        Qt6::DataVisualization
        Qt6::TextToSpeech
        PkgConfig::FFTW3
)

# ---------------------------------------------------------------------------
# 精简版：只做「参数配置 / 数据解析 / 视频与 RD 谱采集」
#
# 去掉的能力：CFAR、DOA 与点云、3D 视图、TCP 点云发布、低配开关。
# 因此也不再需要 Network / DataVisualization 两个模块。
# 数据处理换成 src_lite/RdWorker（只算 RD 谱），采集与摄像头、语音播报直接复用
# src 下已经验证过的实现，保证两个版本落盘格式与采集起停播报一致。
# ---------------------------------------------------------------------------
add_executable(RadarSystemLite
    src_lite/main_lite.cpp
    src_lite/LiteMainWindow.h
    src_lite/LiteMainWindow.cpp
    src_lite/RdWorker.h
    src_lite/RdWorker.cpp
    src_lite/CaptureReplay.h
    src_lite/CaptureReplay.cpp
    src_lite/Iwr6843RdWorker.h
    src_lite/Iwr6843RdWorker.cpp
    src_lite/SkyRelyRadar.h
    src_lite/SkyRelyRadar.cpp
    src/SerialManager.h
    src/DataArrival.h
    src/SerialManager.cpp
    src/CommandSequencer.h
    src/CommandSequencer.cpp
    src/LogManager.h
    src/LogManager.cpp
    src/RadarParser.h
    src/RadarParser.cpp
    src/ParseWorker.h
    src/ParseWorker.cpp
    src/CameraSync.h
    src/CameraSync.cpp
    src/RealSenseApi.h
    src/RealSenseController.h
    src/RealSenseController.cpp
    src/IrCameraApi.h
    src/IrCameraController.h
    src/IrCameraController.cpp
    src/Iwr6843Radar.h
    src/Iwr6843Radar.cpp
    src/Iwr6843Recorder.h
    src/Iwr6843Recorder.cpp
    src/SimpleFft.h
    src/SessionAlign.h
    src/SessionAlign.cpp
    src/RecordingManager.h
    src/RecordingManager.cpp
    src/CountdownAnnouncer.h
    src/CountdownAnnouncer.cpp
    src/PointCloudTypes.h
)

target_include_directories(RadarSystemLite PRIVATE src src_lite)

# IWR6843 的 CLI 口靠 HKLM\SYSTEM\...\Enum 里的 PortName 反查 MI_00/MI_03
if(WIN32)
    # advapi32：IWR6843 的注册表反查；setupapi：红外热像模组设备在线枚举
    target_link_libraries(RadarSystemLite PRIVATE advapi32 setupapi)
endif()

# Qt6::Network 是 IWR6843 这条链路要的：DCA1000 走 UDP（4096 命令 / 4098 数据）
target_link_libraries(RadarSystemLite
    PRIVATE
        Qt6::Widgets
        Qt6::SerialPort
        Qt6::Network
        Qt6::Multimedia
        Qt6::TextToSpeech
        PkgConfig::FFTW3
)

# 发布包里主程序落在 bin/ 下、根目录放启动器，两者都叫 RadarSystemLite.exe 容易
# 混淆，所以主程序输出名带 Core 后缀；启动器由 tools/deploy_lite.py 复制成根目录
# 的 RadarSystemLite.exe（用户双击/命令行调用的都是它）。
#
# WIN32_EXECUTABLE：链接成 GUI 子系统。默认的 CUI 子系统双击运行时，系统会为
# 它分配一个控制台窗口（那个多出来的黑框）。设置成 ON 之后 Qt6::Core 会自动链
# 入 Qt6::EntryPointPrivate 提供的 WinMain 转发（顺带把 main 重命名为 qMain），
# 所以源码里的 main() 不用动。--selftest 的输出不受影响：从命令行启动时标准
# 句柄照常继承，只是不再有专属控制台可打印。
set_target_properties(RadarSystemLite PROPERTIES
    OUTPUT_NAME RadarSystemLiteCore
    WIN32_EXECUTABLE ON
)

# 启动器：纯 Win32，不链接 Qt，静态链接 gcc/stdc++ 运行时。目的是在 PATH 生效
# 之前就能跑起来 —— 它负责把 bin/ 与 libs/* 注入 PATH，再拉起主程序。
#
# 它自己也得是 GUI 子系统：CUI 的启动器双击时一样会先弹出一个控制台窗口，
# 哪怕它随后只做 CreateProcess。改成 GUI 之后入口是 WinMain，命令行参数全部
# 用 GetCommandLineW() 取原文，不经过 CRT 的 ANSI 解析。
add_executable(RadarSystemLauncher tools/launcher/launcher.cpp)
set_target_properties(RadarSystemLauncher PROPERTIES
    OUTPUT_NAME Launcher
    WIN32_EXECUTABLE ON
)
target_link_libraries(RadarSystemLauncher PRIVATE user32)
if(MINGW)
    # 完全静态链接：只留 KERNEL32/USER32/UCRT 这些系统 DLL。
    # 只用 -static-libgcc/-static-libstdc++ 不够 —— 它们不含 libwinpthread，
    # 而 std::wstring 的构造会拉进 winpthread。启动器必须在 PATH 生效之前
    # 就能跑起来，所以一个外部依赖都不能有。
    target_link_options(RadarSystemLauncher PRIVATE -static)
endif()

# DCA1000 网口配置工具：随发布包分发的独立小程序，和主程序权限解耦。
# 双击时自己申请管理员权限，把接 DCA 的网卡设成 192.168.33.30/24；
# --list 只枚举网卡。静态链接，拷到新电脑即可运行。
add_executable(DcaNetworkSetup tools/network_setup/dca_network_setup.cpp)
set_target_properties(DcaNetworkSetup PROPERTIES
    OUTPUT_NAME DcaNetworkSetup
    WIN32_EXECUTABLE ON
)
target_link_libraries(DcaNetworkSetup PRIVATE iphlpapi shell32 user32 advapi32 ws2_32)
if(MINGW)
    target_link_options(DcaNetworkSetup PRIVATE -static)
endif()
