cmake_minimum_required(VERSION 3.16)
project(RadarSystem LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_AUTOMOC ON)
set(CMAKE_AUTORCC ON)
set(CMAKE_AUTOUIC ON)

find_package(Qt6 REQUIRED COMPONENTS Widgets SerialPort Network)
find_package(PkgConfig REQUIRED)
pkg_check_modules(FFTW3F REQUIRED IMPORTED_TARGET fftw3f)

add_executable(RadarSystem
    src/main.cpp
    src/MainWindow.h
    src/MainWindow.cpp
    src/SerialManager.h
    src/SerialManager.cpp
    src/DataBuffer.h
    src/RadarParser.h
    src/RadarParser.cpp
    src/ParseWorker.h
    src/ParseWorker.cpp
    src/ProcessingWorker.h
    src/ProcessingWorker.cpp
    src/PointCloudTypes.h
    src/TcpPointCloudServer.h
    src/TcpPointCloudServer.cpp

)

target_link_libraries(RadarSystem
    PRIVATE
        Qt6::Widgets
        Qt6::SerialPort
        Qt6::Network
        PkgConfig::FFTW3F
)
