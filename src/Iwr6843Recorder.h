#pragma once

#include <QByteArray>
#include <QFile>
#include <QJsonObject>
#include <QObject>
#include <QString>
#include <QThread>

#include <atomic>

#include "Iwr6843Radar.h"
#include "SessionSync.h"

class QTimer;

// IWR6843 原始 ADC 落盘。
//
// 参与四路同步采集时，它和其他三路同处一个会话目录，四路各存一个数据文件：
//
//   captures/capture_<时间戳>/
//     session.json         四路共同时基（t0）与各流清单 —— 事后对齐的入口
//     video.avi            ① RGB
//     depth.raw            ② 深度
//     huawei.dat           ③ 华为雷达
//     ti.bin               ④ TI 雷达（本文件，整帧原始 ADC，已按流起点对齐）
//     ti_timestamps.csv    ④ TI 每帧：帧号、墙钟、相对 t0 偏移、字节偏移、包数、是否补零
//     ti_metadata.json     ④ 波形参数、派生指标、实测帧率/丢包、配置原文
//
// 单独推流（不点「开始采集」，例如只做 RD 观察）时不落盘；自测模式仍可
// 走 start() 自己建一个 captures/iwr6843_<时间戳>/ 目录。
//
// 写盘在独立线程里做：7.9 MB/s 连续追加，放主线程会让 RD 预览和视频一起抖。
class Iwr6843Writer : public QObject
{
    Q_OBJECT

public slots:
    bool openFiles(const QString &dirPath, const Iwr6843Params &params, bool saveRaw,
                   qint64 sessionStartMs, SessionSyncCollector *sync);
    void writeFrame(const QByteArray &frame, qint64 tsMs, int packetsInFrame, bool gapFilled);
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
    int gapFrames_ = 0;          // 补过零的坏帧（csv 里 gapFilled=1）
    int sinceFlush_ = 0;
    qint64 startedAtMs_ = 0;
    qint64 sessionStartMs_ = 0;  // 本次采集的 t0（四路共同时基，0=独立落盘）
    qint64 firstTsMs_ = 0;       // 首帧/末帧时间戳：帧率按帧间隔算，别按「开录→关文件」
    qint64 lastTsMs_ = 0;
    SessionSyncCollector *sync_ = nullptr; // 四路帧索引收集器（可为空）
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

    // 独立目录（自测 / 单路调试）：captures/iwr6843_<时间戳>/
    bool start(const Iwr6843Params &params, bool saveRaw, QString *error);
    // 指定目录（四路同步采集）：直接写进会话根目录（ti.bin / ti_timestamps.csv），
    // sessionStartMs 为采集窗口起点，逐帧记进 csv 的 offsetMs，事后按同一 t0 对齐
    bool startIn(const QString &dirPath, qint64 sessionStartMs, const Iwr6843Params &params,
                 bool saveRaw, QString *error);
    // 四路帧索引收集器（四路共用，由主线程创建）。必须在 startIn 之前设置。
    void setSyncCollector(SessionSyncCollector *c) { syncCollector_ = c; }
    // 整帧落盘。**任意线程可调**：UDP 收包线程直接调用它（见 LiteMainWindow
    // 里的直连）—— 只做一次原子判断 + 一次事件投递，393 KB × 20 fps 的帧
    // 不经过 UI 线程，界面卡顿不会让 ADC 落盘的时间轴错位。
    void saveFrame(const QByteArray &frame, qint64 tsMs, int packetsInFrame, bool gapFilled);
    // 收尾：关文件、写 metadata.json，完成后发 finished
    void finish(const QJsonObject &meta);

signals:
    void finished(const QString &dirPath, int frames, qint64 bytes);
    void progress(int frames, qint64 bytes);
    void errorOccurred(const QString &text);
    void writeFrameRequested(const QByteArray &frame, qint64 tsMs, int packetsInFrame,
                             bool gapFilled);
    void closeRequested(const QJsonObject &meta);

private:
    QThread thread_;
    Iwr6843Writer *writer_ = nullptr;
    // UDP 收包线程会直接读它（saveFrame），主线程负责改
    std::atomic<bool> recording_{false};
    QString dirPath_;
    int framesSaved_ = 0;
    qint64 bytesSaved_ = 0;
    SessionSyncCollector *syncCollector_ = nullptr;
};
