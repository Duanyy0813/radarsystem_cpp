#pragma once

#include <QMainWindow>
#include <QString>
#include <QQueue>
#include <QThread>
#include <QTimer>
#include <QVector>

#include "CommandSequencer.h"
#include "RadarParser.h"
#include "SerialManager.h"
#include "TcpPointCloudServer.h"

class CameraSyncController;
class CountdownAnnouncer;
class RecordingManager;
class PointCloud3DView;
class QCheckBox;
class QSpinBox;

class QComboBox;
class QLabel;
class QListWidget;
class QPushButton;
class QTextEdit;
class QImage;
class ParseWorker;
class ProcessingWorker;

class MainWindow : public QMainWindow
{
    Q_OBJECT

public:
    explicit MainWindow(QWidget *parent = nullptr);
    ~MainWindow() override;

private slots:
    void refreshPorts();
    void onConnectClicked();
    void onDisconnectClicked();
    void loadCommandsFromFile();
    // 从指定路径加载命令文件（支持 #delay <ms> 时序标注）；失败弹窗并返回 false
    bool loadCommandFile(const QString &filePath);
    void startCommandSequence();
    // 一键完整配置：加载随程序分发的 commond_official.txt（官方流程逐帧提取）
    // 并立即按锁步 + 时序下发，等价于官方上位机的 Start 按钮
    void startOfficialConfig();
    void sendSelectedCommand();
    void stopRadar();
    void continueRadar();
    void loadDataFile();
    void processLoadedData();
    void sendNextDataChunk();
    void onSerialDataReceived(const QByteArray &data);
    void onSerialError(const QString &errorText);
    void updateRates();
    void onCommandItemStarted(int index, const QString &label);
    void onCommandItemFinished(int index, bool ok, int status, int retries);
    // 串口是否处于"命令低延迟"模式（配置阶段），避免重复跨线程调用
    void setSerialLowLatency(bool on);
    void refreshCameraList();
    void onCameraStartClicked();
    void onCameraError(const QString &text);
    void onStartRecordClicked();
    // 采集倒计时：只更新 UI 大字倒计时（采集期间不播报）
    void onCaptureCountdown(int remainingSec, int totalSec);
    void onFrameProcessed(int pointCount, const QImage &rdImage, qint64 frameTimestampMs);
    void onFrameParsed(const RadarFrame &frame);
    void onParserSpeedUpdated(double fps);
    void onTcpStatusChanged(bool listening, quint16 port, int clientCount, const QString &lastError);
    void onTcpFrameSent(qint64 sequence);
    // 点云发布开关：默认关闭（低配机、现场测试大多不需要 TCP 输出）
    void onTcpPublishToggled(bool enabled);
    // CFAR + 点云总开关：关闭时只算到 RD 谱图，不检测、不成云、不落 points.jsonl
    void onCfarToggled(bool enabled);
    // 低配模式：隔帧处理 + 降低界面刷新率（录制期间自动恢复全帧）
    void onLowSpecToggled(bool enabled);
    void updateTcpStatus();

signals:
    // 第二参数是串口侧打的到达时刻标记；回放没有真实到达时刻，传空表，
    // 由 ParseWorker 按「投递那一刻」补戳。
    void rawDataArrived(const QByteArray &data, const QVector<ArrivalMark> &marks);
    void startTcpServer(quint16 port);

private:
    void buildUi();
    void logMessage(const QString &message);
    // 真正调用 RecordingManager::start（由播报结束信号或超时触发）
    void beginCapture();

    SerialManager *serialManager_ = nullptr;
    QThread *serialThread_ = nullptr;
    QThread parseThread_;
    QThread tcpThread_;
    ParseWorker *parseWorker_ = nullptr;
    TcpPointCloudServer *tcpPointCloudServer_ = nullptr;
    QVector<QThread *> processThreads_;
    QVector<ProcessingWorker *> processingWorkers_;
    int nextProcessWorkerIndex_ = 0;

    QComboBox *portCombo_ = nullptr;
    QComboBox *baudCombo_ = nullptr;
    QPushButton *refreshButton_ = nullptr;
    QPushButton *connectButton_ = nullptr;
    QPushButton *disconnectButton_ = nullptr;
    QPushButton *loadCmdButton_ = nullptr;
    QPushButton *sendSequenceButton_ = nullptr;
    QPushButton *officialConfigButton_ = nullptr;
    QPushButton *sendCmdButton_ = nullptr;
    QPushButton *stopCmdButton_ = nullptr;
    QPushButton *continueCmdButton_ = nullptr;
    QPushButton *loadDataButton_ = nullptr;
    QPushButton *processDataButton_ = nullptr;
    QListWidget *commandList_ = nullptr;
    QTextEdit *logText_ = nullptr;
    QLabel *rxRateLabel_ = nullptr;
    QLabel *processRateLabel_ = nullptr;
    QLabel *pointsLabel_ = nullptr;
    QLabel *tcpStatusLabel_ = nullptr;
    QLabel *currentFrameLabel_ = nullptr;
    QCheckBox *tcpPublishCheck_ = nullptr;   // 点云发布（TCP 9000）总开关
    bool tcpPublishEnabled_ = false;         // false 时不监听、不序列化、不广播
    QCheckBox *lowSpecCheck_ = nullptr;      // 低配模式：隔帧处理 + 更低刷新率
    bool lowSpecMode_ = false;
    QCheckBox *cfarCheck_ = nullptr;         // CFAR + 点云（关闭=只显示图像与 RD 谱图）
    bool cfarEnabled_ = false;
    // CFAR 关闭时代替 3D 视图占位的说明面板（隐藏真正的 Q3DScatter，
    // 低配机上连 OpenGL 场景都不建）
    QLabel *cloudPlaceholder_ = nullptr;
    int frameSkipCounter_ = 0;               // 隔帧处理用（仅低配模式且未录制时生效）
    qint64 processedFrameCount_ = 0;         // 已处理帧数（与 TCP 是否开启无关）
    bool serialLowLatency_ = false;          // 配置阶段关了串口批聚合
    QLabel *rdMapLabel_ = nullptr;
    // 3D 点云视图（Q3DScatter）：显示时经 RadarPose 把雷达本地坐标映射到全局坐标
    PointCloud3DView *pointCloudView_ = nullptr;
    QLabel *cameraLabel_ = nullptr;
    QLabel *cameraStatusLabel_ = nullptr;
    QComboBox *cameraCombo_ = nullptr;
    QPushButton *cameraStartButton_ = nullptr;

    // 摄像头与雷达帧的时间对齐（详见 CameraSync.h 的同步模型说明）
    CameraSyncController *cameraSync_ = nullptr;
    QTimer cameraLiveTimer_;          // 雷达停流时回退为实时显示
    qint64 lastRadarFrameTsMs_ = 0;   // 最近一帧雷达帧的采集时间戳
    qint64 lastSyncDisplayTsMs_ = 0;  // 最近一次按同步模式刷新画面的时刻
    bool cameraSyncedMode_ = false;  // true=跟随雷达帧，false=实时直通

    // 定时采集（原始字节 + 每帧 RD/点云/对齐视频，详见 RecordingManager.h）
    RecordingManager *recorder_ = nullptr;
    QSpinBox *captureSecondsSpin_ = nullptr;
    QPushButton *recordButton_ = nullptr;
    QLabel *recStatusLabel_ = nullptr;
    QLabel *recCountdownLabel_ = nullptr;      // 大字号倒计时
    QCheckBox *speechCheck_ = nullptr;         // 是否语音播报
    CountdownAnnouncer *announcer_ = nullptr;  // 采集开始/结束语音（Qt TextToSpeech）
    bool captureStopManual_ = false;           // 提前手动停止（用于播报「已停止」而非「完成」）
    // 点 Record 后先播「开始采集」，播完才真正开录（见 beginCapture）
    bool pendingCaptureStart_ = false;
    int pendingCaptureSec_ = 0;
    QStringList pendingCaptureNotes_;

    QTimer rateTimer_;
    qint64 rxBytesThisSecond_ = 0;
    int framesThisSecond_ = 0;
    int lastFramePointCount_ = 0;
    // 界面渲染节流：RD 谱图与摄像头预览的最小重绘间隔（毫秒）。
    // 数据链路（TCP 发布 / 录制 / 统计）不受影响，只降低画面刷新率。
    qint64 uiPaintIntervalMs_ = 100;
    qint64 lastUiPaintMs_ = 0;
    double parserFps_ = 0.0;
    bool tcpListening_ = false;
    quint16 tcpPort_ = 0;
    int tcpClientCount_ = 0;
    QString tcpLastError_;
    qint64 lastSentFrameSequence_ = 0;
    CommandSequencer commandSequencer_;
    QVector<CommandSequencer::Item> pendingCommands_;
    QTimer *dataProcessTimer_ = nullptr;
    QByteArray loadedData_;
    int dataSendPos_ = 0;
};
