#pragma once

#include <QMainWindow>
#include <QThread>
#include <QTimer>
#include <QVector>

#include <QImage>

#include "CommandSequencer.h"
#include "RadarParser.h"
#include "SerialManager.h"

class CameraSyncController;
class ParseWorker;
class RdWorker;
class RecordingManager;
class QCheckBox;
class QComboBox;
class QLabel;
class QPushButton;
class QSpinBox;
class QTextEdit;
class QImage;

// 精简版主窗口：只做「配置雷达 → 收数据 → 出 RD 谱 → 采视频和原始数据」。
//
// 相对完整版删掉的东西：CFAR、DOA/点云、3D 视图、TCP 点云发布、语音播报、
// 低配模式开关（不再需要，处理链本身只有 RD 谱），以及一套多 worker 池
// （RD 谱单帧约 8 ms，一个线程就能轻松跟上 16 fps）。
//
// 线程布局：
//   串口线程   SerialManager      读字节 + 批聚合（HighPriority）
//   解析线程   ParseWorker        字节 -> RadarFrame（HighPriority）
//   处理线程   RdWorker           RadarFrame -> 128x128 RD 图
//   写线程     RecordingWriter    采集落盘（不用时也一直存在，占用可忽略）
//   主线程     UI + 采集调度
class LiteMainWindow : public QMainWindow
{
    Q_OBJECT

public:
    explicit LiteMainWindow(QWidget *parent = nullptr);
    ~LiteMainWindow() override;

    // 无人值守自测（--selftest <dat>）：把录制文件按真实速率回放，等数据流稳定
    // 后自动开一次 3 秒采集，校验产物（帧数、frames.csv 行数、raw 字节数）后退出。
    // 返回码 0=通过。用于在没有雷达/摄像头的情况下验证「解析 -> RD 谱 -> 落盘」
    // 整条链路没有被精简改坏。
    void startSelfTest(const QString &datPath, int captureSeconds);

private slots:
    void refreshPorts();
    void onConnectClicked();
    void onDisconnectClicked();

    // 雷达配置
    void startOfficialConfig();
    void loadCommandsFromFile();
    void sendPendingCommands();
    void stopRadar();     // 暂停：让雷达停止推流（进命令模式）
    void continueRadar(); // 继续：退出命令模式，恢复推流

    // 数据源（无雷达时用录制文件回放，验证解析与显示链路）
    void loadDataFile();
    void feedLoadedData();

    // 摄像头
    void refreshCameras();
    void onCameraStartClicked();

    // 采集
    void onRecordClicked();
    void onCaptureCountdown(int remainingSec, int totalSec);

    // 数据链路
    void onSerialData(const QByteArray &data);
    void onFrameParsed(const RadarFrame &frame);
    void onFrameProcessed(const QImage &rdImage, qint64 frameTimestampMs,
                          int chirpCount, int sampleCount);
    void updateStatus();

private:
    void buildUi();
    void buildDataPipeline();
    void logMessage(const QString &text);
    bool loadCommandFile(const QString &filePath);
    void setSerialLowLatency(bool on);
    // 采集开始/结束时要切换的两件事：摄像头是否编原始 JPEG、处理队列是否允许丢帧
    void setCaptureMode(bool on);
    QString sourceDescription() const;
    // 窗口尺寸变化时用缓存的最后一帧重画（否则缩放后画面会停在旧尺寸上）
    void resizeEvent(QResizeEvent *event) override;
    void paintVideo();
    void paintRd();

    // ---- 串口与命令 ----
    SerialManager *serialManager_ = nullptr;
    QThread *serialThread_ = nullptr;
    CommandSequencer commandSequencer_;
    QVector<CommandSequencer::Item> pendingCommands_;
    bool serialLowLatency_ = false;

    // ---- 解析与处理 ----
    ParseWorker *parseWorker_ = nullptr;
    QThread parseThread_;
    RdWorker *rdWorker_ = nullptr;
    QThread rdThread_;

    // ---- 摄像头 ----
    CameraSyncController *cameraSync_ = nullptr;
    QTimer cameraLiveTimer_;
    qint64 lastRadarFrameTsMs_ = 0;
    qint64 lastSyncDisplayTsMs_ = 0;

    // ---- 采集 ----
    RecordingManager *recorder_ = nullptr;

    // ---- 回放 ----
    QTimer dataFeedTimer_;
    QByteArray loadedData_;
    qint64 loadPos_ = 0;
    // 自测模式下把回放字节同时喂给采集器，等价于真实串口来数据
    bool selfTest_ = false;
    qint64 selfTestRawBytes_ = 0;

    // ---- 界面 ----
    QComboBox *portCombo_ = nullptr;
    QComboBox *baudCombo_ = nullptr;
    QPushButton *refreshPortButton_ = nullptr;
    QPushButton *connectButton_ = nullptr;
    QPushButton *disconnectButton_ = nullptr;

    QPushButton *officialConfigButton_ = nullptr;
    QPushButton *loadCmdButton_ = nullptr;
    QPushButton *sendCmdButton_ = nullptr;
    QPushButton *stopCmdButton_ = nullptr;
    QPushButton *continueCmdButton_ = nullptr;
    QLabel *cfgStatusLabel_ = nullptr;

    QComboBox *cameraCombo_ = nullptr;
    QPushButton *cameraRefreshButton_ = nullptr;
    QPushButton *cameraButton_ = nullptr;
    QLabel *cameraStatusLabel_ = nullptr;

    QCheckBox *saveVideoCheck_ = nullptr;
    QCheckBox *saveRadarCheck_ = nullptr;
    QSpinBox *captureSecondsSpin_ = nullptr;
    QPushButton *recordButton_ = nullptr;
    QLabel *recStatusLabel_ = nullptr;
    QLabel *recCountdownLabel_ = nullptr;

    QLabel *videoLabel_ = nullptr;
    QLabel *rdMapLabel_ = nullptr;
    QLabel *rxRateLabel_ = nullptr;
    QLabel *frameRateLabel_ = nullptr;
    QLabel *parserLabel_ = nullptr;
    QTextEdit *logText_ = nullptr;
    QPushButton *loadDataButton_ = nullptr;

    // ---- 统计与节流 ----
    QTimer rateTimer_;
    qint64 rxBytesThisSecond_ = 0;
    int framesThisSecond_ = 0;
    qint64 processedFrames_ = 0;
    double parserFps_ = 0.0;
    qint64 lastUiPaintMs_ = 0;
    QImage lastRdImage_;   // 缓存的最后一帧 RD 谱（resize 时重画用）
    QImage lastCamImage_;  // 缓存的最后一帧视频预览
    // 界面重绘最小间隔。RD 图 128x128 放大到面板 + 视频预览缩放是这个窗口里
    // 唯一会占主线程的活；数据链路（解析/处理/落盘）都在别的线程，与它无关。
    static constexpr qint64 kUiPaintIntervalMs = 80;
};
