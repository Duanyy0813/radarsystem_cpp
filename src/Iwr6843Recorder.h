#pragma once

#include <QByteArray>
#include <QFile>
#include <QJsonObject>
#include <QObject>
#include <QString>
#include <QThread>

#include "Iwr6843Radar.h"

class QTimer;

// IWR6843 原始 ADC 落盘。
//
// 与华为雷达的 RecordingManager 完全独立：那套是「串口字节 + 视频 + 深度」的
// 配对落盘，这里只有一条源源不断的 UDP 帧流（20 Hz × 393 KB ≈ 7.9 MB/s），
// 硬塞进 RecordBundle 反而会把两套时序搅在一起。两路雷达同时采集时，各自
// 生成自己的 captures/ 子目录，互不影响。
//
//   captures/iwr6843_<时间戳>/
//     iwr6843_adc.bin      整帧原始 ADC（已按流起点对齐，帧长恒为 frameBytes）
//     iwr6843_frames.csv   帧索引：序号、时间戳、字节偏移、本帧包数
//     metadata.json        波形参数、派生指标、实测帧率/丢包、配置原文
//
// 写盘在独立线程里做：7.9 MB/s 连续追加，放主线程会让 RD 预览和视频一起抖。
class Iwr6843Writer : public QObject
{
    Q_OBJECT

public slots:
    bool openFiles(const QString &dirPath, const Iwr6843Params &params, bool saveRaw);
    void writeFrame(const QByteArray &frame, qint64 tsMs, int packetsInFrame);
    void closeFiles(const QJsonObject &meta);

signals:
    void frameWritten(int frames, qint64 bytes);
    void closed(const QString &dirPath, int frames, qint64 bytes);
    void ioError(const QString &text);

private:
    QString dirPath_;
    QFile raw_;
    QFile csv_;
    Iwr6843Params params_;
    bool saveRaw_ = true;
    int frames_ = 0;
    qint64 bytes_ = 0;
    int sinceFlush_ = 0;
    qint64 startedAtMs_ = 0;
    qint64 firstTsMs_ = 0;       // 首帧/末帧时间戳：帧率按帧间隔算，别按「开录→关文件」
    qint64 lastTsMs_ = 0;
};

class Iwr6843Recorder : public QObject
{
    Q_OBJECT

public:
    explicit Iwr6843Recorder(QObject *parent = nullptr);
    ~Iwr6843Recorder() override;

    bool isRecording() const { return recording_; }
    QString dirPath() const { return dirPath_; }
    int framesSaved() const { return framesSaved_; }
    qint64 bytesSaved() const { return bytesSaved_; }

    // 建目录 + 打开文件（同步返回，失败原因给 error）
    bool start(const Iwr6843Params &params, bool saveRaw, QString *error);
    void saveFrame(const QByteArray &frame, qint64 tsMs, int packetsInFrame);
    // 收尾：关文件、写 metadata.json，完成后发 finished
    void finish(const QJsonObject &meta);

signals:
    void finished(const QString &dirPath, int frames, qint64 bytes);
    void progress(int frames, qint64 bytes);
    void errorOccurred(const QString &text);
    void writeFrameRequested(const QByteArray &frame, qint64 tsMs, int packetsInFrame);
    void closeRequested(const QJsonObject &meta);

private:
    QThread thread_;
    Iwr6843Writer *writer_ = nullptr;
    bool recording_ = false;
    QString dirPath_;
    int framesSaved_ = 0;
    qint64 bytesSaved_ = 0;
};
