#pragma once

#include <QByteArray>
#include <QFile>
#include <QJsonObject>
#include <QObject>
#include <QString>
#include <QThread>

#include <atomic>
#include <functional>

#include "Iwr6843Radar.h"

class QTimer;

// IWR6843 原始 ADC 落盘。
//
// 两条路径，取决于它是否挂进了四路同步采集：
//
// ① 会话模式（点了「开始采集」且四路同采）—— 本类不持有任何文件。
//    saveFrame 只把整帧转发给会话写线程（RecordingWriter），由那边和视频/
//    深度/华为一起做对齐，只有四路都配上的帧才写进会话根目录的 ti.bin。
//    这样四路的帧数严格相等，第 i 帧就是第 i 个对齐单元。
//
// ② 独立落盘（只推流、自测、单路调试）—— 自己建一个目录，自己写：
//      captures/iwr6843_<时间戳>/ 或指定的会话目录
//        ti.bin              整帧原始 ADC，逐帧连续追加
//        ti_timestamps.csv   帧号/时刻/字节偏移/包数/补零（单路时没有对齐表可依）
//        ti_metadata.json    波形参数、派生指标、实测帧率/丢包、配置原文
//
// 写盘在独立线程里做：7.9 MB/s 连续追加，放主线程会让 RD 预览和视频一起抖。
// 会话模式下这条线程不参与（帧直接投给会话写线程）。
class Iwr6843Writer : public QObject
{
    Q_OBJECT

public slots:
    bool openFiles(const QString &dirPath, const Iwr6843Params &params, bool saveRaw,
                   qint64 sessionStartMs);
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
    qint64 sessionStartMs_ = 0;  // 本次采集的 t0（0=独立落盘）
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

    // 独立目录（自测 / 单路调试）：captures/iwr6843_<时间戳>/
    bool start(const Iwr6843Params &params, bool saveRaw, QString *error);
    // 指定目录并自己写文件（单路调试）：ti.bin / ti_timestamps.csv / ti_metadata.json
    bool startIn(const QString &dirPath, qint64 sessionStartMs, const Iwr6843Params &params,
                 bool saveRaw, QString *error);
    // 会话模式：挂进四路同步采集。本类**不持有文件**，整帧原样转给会话写线程，
    // 由它和另外三路一起对齐后再写 ti.bin。必须先 setSessionSink。
    // 时钟与 ti_metadata.json 都由会话侧统一负责（四路共用一个 t0）。
    using SessionSink = std::function<void(const QByteArray &frame, qint64 tsMs,
                                           int packetsInFrame, bool gapFilled)>;
    void setSessionSink(SessionSink sink) { sessionSink_ = std::move(sink); }
    bool hasSessionSink() const { return bool(sessionSink_); }
    bool startSession(const QString &dirPath, qint64 sessionStartMs, QString *error);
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
    // 会话模式下的落盘通道（非空 = 不自己写文件）
    SessionSink sessionSink_;
    std::atomic<int> sessionFrames_{0};
    std::atomic<qint64> sessionBytes_{0};
};
