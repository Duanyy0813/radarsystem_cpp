# Radar Realtime Detection System (Skeleton)

This project provides a C++/Qt skeleton for:

- UI for serial port selection and connection
- Loading commands from a `.txt` file and sending selected commands
- Reading serial bytes into a buffer
- Parsing bytes into radar frame data format
- Displaying receive/processing rates in UI
- Broadcasting each processed point-cloud frame through TCP

## Build (MSYS2 UCRT64)

Run these commands inside **MSYS2 UCRT64 shell**:

```bash
pacman -S --needed mingw-w64-ucrt-x86_64-toolchain mingw-w64-ucrt-x86_64-cmake mingw-w64-ucrt-x86_64-qt6-base mingw-w64-ucrt-x86_64-qt6-serialport
cmake -S . -B build -G Ninja
cmake --build build
./build/RadarSystem.exe
```

## TCP Point Cloud Output

- The app starts a TCP server on `0.0.0.0:9000` by default.
- Every processed frame is sent as one line of compact JSON.
- Message type is `point_cloud_frame`.
- Each frame includes `sequence`, `timestamp`, `chirpCount`, `sampleCount`, and `points`.
- Each point includes `x`, `y`, `z`, `velocity`, `intensity`, `rangeBin`, and `dopplerBin`.

## Radar Parse Interface

- Data structures: `RadarFrame`, `PointCloudPoint`, `PointCloudFrame`
- Parser class: `RadarParser::consume(const QByteArray &raw)`
- Current parser is a demo protocol parser and can be replaced by your radar protocol.

## Main Files

- `src/MainWindow.*`: UI, command loading/sending, rate display
- `src/SerialManager.*`: serial open/close/read/write
- `src/DataBuffer.h`: byte buffer helper
- `src/RadarParser.*`: parser interface and demo implementation
