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
    src/RecordingManager.h
    src/RecordingManager.cpp
    src/CountdownAnnouncer.h
    src/CountdownAnnouncer.cpp
    src/PointCloudTypes.h
)

target_include_directories(RadarSystemLite PRIVATE src src_lite)

target_link_libraries(RadarSystemLite
    PRIVATE
        Qt6::Widgets
        Qt6::SerialPort
        Qt6::Multimedia
        Qt6::TextToSpeech
        PkgConfig::FFTW3
)
