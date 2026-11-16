#include "MainWindow.h"
#include "CameraSync.h"
#include "CountdownAnnouncer.h"
#include "LogManager.h"
#include "ParseWorker.h"
#include "PointCloud3DView.h"
#include "ProcessingWorker.h"
#include "RecordingManager.h"

#include <QCheckBox>
#include <QComboBox>
#include <QColor>
#include <QCoreApplication>
#include <QDateTime>
#include <QDir>
#include <QFile>
#include <QFileDialog>
#include <QHBoxLayout>
#include <QImage>
#include <QLabel>
#include <QListWidgetItem>
#include <QListWidget>
#include <QMessageBox>
#include <QPixmap>
#include <QPushButton>
#include <QRegularExpression>
#include <QSerialPortInfo>
#include <QSpinBox>
#include <QTextEdit>
#include <QtGlobal>
#include <QVBoxLayout>
#include <QWidget>

namespace
{
const QByteArray kCmdHeader = QByteArray::fromHex("FDFCFBFA");
const QByteArray kCmdTrailer = QByteArray::fromHex("04030201");

bool isRadarCommandFrame(const QByteArray &bytes)
{
    return bytes.size() >= 10 && bytes.startsWith(kCmdHeader) && bytes.endsWith(kCmdTrailer);
}

// 生成日志用的命令描述，例如 cmd=0x0012 sub=0x0001
QString describeCommandFrame(const QByteArray &bytes)
{
    if (!isRadarCommandFrame(bytes)) {
        return QStringLiteral("text");
    }
    const quint16 cmd = static_cast<quint8>(bytes.at(6))
                        | (static_cast<quint8>(bytes.at(7)) << 8);
    QString label = QStringLiteral("cmd=0x%1").arg(cmd, 4, 16, QLatin1Char('0'));
    // 这几个命令的载荷首字是子参数号，写进日志便于定位是哪一条配置
    const bool hasSubId = cmd == 0x0001 || cmd == 0x0012 || cmd == 0x0014 || cmd == 0x0016
                          || cmd == 0x0020;
    if (hasSubId && bytes.size() >= 12) {
        const quint16 sub = static_cast<quint8>(bytes.at(8))
                            | (static_cast<quint8>(bytes.at(9)) << 8);
        label += QStringLiteral(" sub=0x%1").arg(sub, 4, 16, QLatin1Char('0'));
    }
    return label;
}
} // namespace

MainWindow::MainWindow(QWidget *parent)
    : QMainWindow(parent)
{
    qRegisterMetaType<RadarFrame>("RadarFrame");
    qRegisterMetaType<PointCloudFrame>("PointCloudFrame");
    buildUi();

    // 串口收发放专用线程：雷达推流速率极高，readyRead 若在主线程处理，
    // 主线程被 3D 渲染等阻塞几毫秒驱动缓冲就会溢出丢字节（表现为
    // ICLT 尾错风暴、帧永远凑不齐、完全无点云），必须与 UI 隔离。
    serialThread_ = new QThread(this);
    serialManager_ = new SerialManager();
    serialManager_->moveToThread(serialThread_);
    QObject::connect(serialThread_, &QThread::finished, serialManager_, &QObject::deleteLater);
    // 数据链路优先级高于界面：低配机上 GUI 一次 1080p 缩放就能占住 CPU
    // 十几毫秒，串口线程若排在后面，驱动缓冲会溢出丢字节（丢包 = 帧凑不齐）。
    // 串口线程本身只是读+转发，占用很低，抬高优先级不会饿死界面。
    serialThread_->start(QThread::HighPriority);

    // 界面日志由 LogManager 统一驱动：同一行同时落文件和显示，
    // 不会出现"界面有、文件没有"的情况。
    connect(&LogManager::instance(), &LogManager::lineWritten, this,
            [this](const QString &category, const QString &text) {
                if (!logText_) {
                    return;
                }
                const QString ts = QDateTime::currentDateTime().toString(QStringLiteral("HH:mm:ss"));
                logText_->append(QStringLiteral("[%1] [%2] %3").arg(ts, category, text));
                // 长时间运行不能无限增长：超过 6000 行先丢掉最旧的 1000 行
                if (logText_->document()->blockCount() > 6000) {
                    QTextCursor cursor(logText_->document());
                    cursor.movePosition(QTextCursor::Start);
                    cursor.movePosition(QTextCursor::Down, QTextCursor::KeepAnchor, 1000);
                    cursor.removeSelectedText();
                }
            });

    connect(refreshButton_, &QPushButton::clicked, this, &MainWindow::refreshPorts);
    connect(connectButton_, &QPushButton::clicked, this, &MainWindow::onConnectClicked);
    connect(disconnectButton_, &QPushButton::clicked, this, &MainWindow::onDisconnectClicked);
    connect(loadCmdButton_, &QPushButton::clicked, this, &MainWindow::loadCommandsFromFile);
    connect(officialConfigButton_, &QPushButton::clicked, this, &MainWindow::startOfficialConfig);
    connect(sendSequenceButton_, &QPushButton::clicked, this, &MainWindow::startCommandSequence);
    connect(sendCmdButton_, &QPushButton::clicked, this, &MainWindow::sendSelectedCommand);
    connect(stopCmdButton_, &QPushButton::clicked, this, &MainWindow::stopRadar);
    connect(continueCmdButton_, &QPushButton::clicked, this, &MainWindow::continueRadar);
    connect(loadDataButton_, &QPushButton::clicked, this, &MainWindow::loadDataFile);
    connect(processDataButton_, &QPushButton::clicked, this, &MainWindow::processLoadedData);
    connect(cameraStartButton_, &QPushButton::clicked, this, &MainWindow::onCameraStartClicked);
    connect(recordButton_, &QPushButton::clicked, this, &MainWindow::onStartRecordClicked);
    connect(serialManager_, &SerialManager::dataReceived, this, &MainWindow::onSerialDataReceived);
    connect(serialManager_, &SerialManager::serialError, this, &MainWindow::onSerialError);
    connect(serialManager_, &SerialManager::stateChanged, this, [this](bool opened) {
        connectButton_->setEnabled(!opened);
        disconnectButton_->setEnabled(opened);
    });

    connect(&rateTimer_, &QTimer::timeout, this, &MainWindow::updateRates);
    rateTimer_.start(1000);

    // 命令下发：严格锁步，收到 ACK 才发下一条；超时先清缓存再重发
    commandSequencer_.setInterCommandDelayMs(2);
    commandSequencer_.setTimeoutMs(300);
    commandSequencer_.setMaxRetries(3);
    // 雷达返回错误码也重试：寄存器没写进去时数据流照样会起来，但参数是旧的，
    // 表现就是“雷达启动了、结果不对”，必须让它有机会重写一次。
    commandSequencer_.setRetryOnStatusError(true);
    commandSequencer_.setRetryDelayMs(60);
    connect(&commandSequencer_, &CommandSequencer::writeRequested, this, [this](const QByteArray &bytes) {
        LogManager::instance().writeHex(QStringLiteral("TX"), bytes);
        QString err;
        if (!serialManager_->sendBytes(bytes, &err)) {
            logMessage(QStringLiteral("[CFG] 发送失败: %1，序列中止").arg(err));
            commandSequencer_.abort();
            setSerialLowLatency(false);
        }
    });
    connect(&commandSequencer_, &CommandSequencer::drainRequested,
            serialManager_, &SerialManager::clearInputBuffer);
    connect(&commandSequencer_, &CommandSequencer::logLine, this, &MainWindow::logMessage);
    connect(&commandSequencer_, &CommandSequencer::itemStarted,
            this, &MainWindow::onCommandItemStarted);
    // 命令是 ACK 锁步的，串口若按推流阶段那样每 8 ms 才交一批，
    // 43 条命令会平白多出几百毫秒。第一条命令开始时切到低延迟。
    connect(&commandSequencer_, &CommandSequencer::itemStarted,
            this, [this](int, const QString &) { setSerialLowLatency(true); });
    connect(&commandSequencer_, &CommandSequencer::itemFinished,
            this, &MainWindow::onCommandItemFinished);
    // 读命令的响应内容：官方流程里 ReadVersion/ReadModuleName 会带回固件信息，
    // 解析出来直接写日志，配置时能立刻确认连的是不是预期的雷达
    connect(&commandSequencer_, &CommandSequencer::readResponse, this,
            [this](int index, const QByteArray &payload) {
        if (payload.size() < 2 || index < 0 || index >= pendingCommands_.size()) {
            return;
        }
        const QByteArray &cmdBytes = pendingCommands_.at(index).bytes;
        if (cmdBytes.size() < 8) {
            return;
        }
        const quint16 cmdId = quint8(cmdBytes.at(6)) | (quint8(cmdBytes.at(7)) << 8);
        // 实测响应负载格式（LogFile ReadVersion/ReadModuleName 的 ACK）:
        //   [保留 0x00][len(2, LE)][data...]，len == 剩余字节数
        // 兼容没有保留字节的形式 [len(2, LE)][data...]
        QByteArray data = payload;
        if (data.size() >= 3 && data.at(0) == 0x00
            && (quint8(data.at(1)) | (quint8(data.at(2)) << 8)) == data.size() - 3) {
            data = data.mid(3);
        } else if (data.size() >= 2
                   && (quint8(data.at(0)) | (quint8(data.at(1)) << 8)) == data.size() - 2) {
            data = data.mid(2);
        }
        QString text = QString::fromLatin1(data);
        for (QChar &ch : text) {
            if (ch.isPrint() == false) {
                ch = QLatin1Char('.');
            }
        }
        switch (cmdId) {
        case 0x0000:
            logMessage(QStringLiteral("[CFG] 雷达版本: %1").arg(text.trimmed()));
            break;
        case 0x0005:
            logMessage(QStringLiteral("[CFG] 模块名称: %1").arg(text.trimmed()));
            break;
        case 0x0011:
            logMessage(QStringLiteral("[CFG] 序列号: %1").arg(text.trimmed()));
            break;
        default:
            logMessage(QStringLiteral("[CFG] 命令 0x%1 响应: %2")
                           .arg(cmdId, 4, 16, QLatin1Char('0'))
                           .arg(QString::fromLatin1(data.toHex(' '))));
            break;
        }
    });
    // 配置阶段收到的都是命令 ACK，数据阶段才开始推 ICLH 帧。切换时复位解析器：
    // 清掉缓冲里的 ACK 字节和配置前的半帧（帧长固定 3072 chirps，无需学习）。
    connect(&commandSequencer_, &CommandSequencer::sequenceFinished,
            this, [this](int sent, int failed) {
                QMetaObject::invokeMethod(parseWorker_, "resetParser", Qt::QueuedConnection);
                // 配置结束、进入推流：恢复串口批聚合，把事件密度压下来
                setSerialLowLatency(false);
                logMessage(QStringLiteral("[CFG] 配置下发完成（成功 %1 / 失败 %2），解析器已复位，"
                                          "等待数据流 (固定帧长 %3 chirps)")
                               .arg(sent)
                               .arg(failed)
                               .arg(RadarProtocol::kChirpsPerFrame));
            });

    parseWorker_ = new ParseWorker();
    parseWorker_->moveToThread(&parseThread_);

    connect(&parseThread_, &QThread::finished, parseWorker_, &QObject::deleteLater);

    connect(this, &MainWindow::rawDataArrived, parseWorker_, &ParseWorker::enqueueData, Qt::QueuedConnection);
    // 串口字节直达解析线程：不再经主线程中转。主线程一旦被面板渲染占住，
    // 中转队列就会积压，解析被推后，而串口侧的驱动缓冲不会等人。
    // enqueueData 内部自带互斥保护队列，可安全地从串口线程排队调用。
    connect(serialManager_, &SerialManager::dataReceived,
            parseWorker_, &ParseWorker::enqueueData, Qt::QueuedConnection);
    connect(parseWorker_, &ParseWorker::frameParsed, this, &MainWindow::onFrameParsed, Qt::QueuedConnection);
    connect(parseWorker_, &ParseWorker::parserSpeedUpdated, this, &MainWindow::onParserSpeedUpdated, Qt::QueuedConnection);
    connect(parseWorker_, &ParseWorker::parserDiagnostics, this, [this](const QString &text) {
        const QStringList lines = text.split(QLatin1Char('\n'), Qt::SkipEmptyParts);
        for (const QString &line : lines) {
            logMessage(line);
        }
    }, Qt::QueuedConnection);
    connect(parseWorker_, &ParseWorker::parserStatsUpdated, this, [this](const QString &text) {
        logMessage(QStringLiteral("[Parser] 统计 %1").arg(text));
    }, Qt::QueuedConnection);

    // 解析线程同理：帧凑不齐就是数据丢失，不能排在界面后面
    parseThread_.start(QThread::HighPriority);

    tcpPointCloudServer_ = new TcpPointCloudServer();
    tcpPointCloudServer_->moveToThread(&tcpThread_);
    connect(&tcpThread_, &QThread::finished, tcpPointCloudServer_, &QObject::deleteLater);
    connect(this, &MainWindow::startTcpServer, tcpPointCloudServer_, &TcpPointCloudServer::startListening, Qt::QueuedConnection);
    connect(tcpPointCloudServer_, &TcpPointCloudServer::logMessage, this, &MainWindow::logMessage, Qt::QueuedConnection);
    connect(tcpPointCloudServer_, &TcpPointCloudServer::statusChanged, this, &MainWindow::onTcpStatusChanged, Qt::QueuedConnection);
    connect(tcpPointCloudServer_, &TcpPointCloudServer::frameSent, this, &MainWindow::onTcpFrameSent, Qt::QueuedConnection);
    tcpThread_.start();

    // ---- 定时采集管理器（必须在创建 ProcessingWorker 之前，才能接上 pointCloudReady）----
    recorder_ = new RecordingManager(this);
    connect(recorder_, &RecordingManager::statusChanged, this, [this](const QString &text) {
        logMessage(text);
        if (text.startsWith(QStringLiteral("[采集] 剩余"))) {
            recStatusLabel_->setText(text);
        } else if (text.startsWith(QStringLiteral("[采集] 开始"))) {
            recStatusLabel_->setText(QStringLiteral("REC: running"));
        }
    });
    connect(recorder_, &RecordingManager::recordingFinished, this,
            [this](const QString &dirPath, int framesSaved, qint64 rawBytes) {
                recordButton_->setText(QStringLiteral("Record"));
                recStatusLabel_->setText(QStringLiteral("REC: %1 frames").arg(framesSaved));
                recCountdownLabel_->setText(QStringLiteral("--"));
                recCountdownLabel_->setStyleSheet(
                    QStringLiteral("color:#2c3e50; font-weight:bold; font-size:20px;"));
                logMessage(QStringLiteral("[采集] 完成：帧 %1，原始 %2 MB，目录 %3")
                               .arg(framesSaved)
                               .arg(rawBytes / (1024.0 * 1024.0), 0, 'f', 2)
                               .arg(QDir::toNativeSeparators(dirPath)));
                // 到时自动收尾播「采集结束」，提前手动停止播「采集已停止」
                announcer_->announceStop(!captureStopManual_);
                captureStopManual_ = false;
                // 录制结束：摄像头不再需要原始分辨率 JPEG
                if (cameraSync_) {
                    cameraSync_->setRecordMode(false);
                }
            });

    // ---- 采集倒计时语音播报（Qt TextToSpeech，Windows 走系统 SAPI 音色）----
    announcer_ = new CountdownAnnouncer(this);
    announcer_->setEnabled(speechCheck_->isChecked());
    connect(announcer_, &CountdownAnnouncer::info, this, &MainWindow::logMessage);
    // 「开始采集」念完才真正开录，避免播报时间占用采集窗口
    connect(announcer_, &CountdownAnnouncer::announcementFinished, this, [this]() {
        if (pendingCaptureStart_) {
            beginCapture();
        }
    });
    // 引擎在构造时就绪，上面的 info 早于连接建立，这里补一条启动日志
    logMessage(QStringLiteral("[播报] %1").arg(announcer_->statusText()));
    connect(speechCheck_, &QCheckBox::toggled, this, [this](bool on) {
        announcer_->setEnabled(on);
        logMessage(QStringLiteral("[播报] 语音播报已%1").arg(on ? QStringLiteral("开启")
                                                              : QStringLiteral("关闭")));
    });
    connect(recorder_, &RecordingManager::countdownTick, this, &MainWindow::onCaptureCountdown);

    const int ideal = QThread::idealThreadCount();
    const int processWorkerCount = qBound(1, ideal - 2, 6);

    // 先把 FFT 计划建好再起 worker：FFTW 的 planner 不能与 fftw_execute 并发，
    // 否则 6 个 worker 首帧同时建计划会崩（堆损坏 / 崩在 libfftw3-3.dll）。
    // 两个长度分别对应多普勒 FFT（kDopplerLoops）和距离 FFT（2 × 每 chirp 采样点，
    // commond 配置固定 128 采样）。若真机采样点不同，首帧会退化为按需建计划，
    // 由 ProcessingWorker 内部的读写锁兜住，只是首帧略慢。
    constexpr int kSamplesPerChirp = 128;
    ProcessingWorker::warmUpFft(RadarProtocol::kDopplerLoops);
    ProcessingWorker::warmUpFft(2 * kSamplesPerChirp);

    for (int i = 0; i < processWorkerCount; ++i) {
        auto *thread = new QThread(this);
        auto *worker = new ProcessingWorker();
        worker->moveToThread(thread);
        connect(thread, &QThread::finished, worker, &QObject::deleteLater);
        connect(worker, &ProcessingWorker::frameProcessed, this, &MainWindow::onFrameProcessed, Qt::QueuedConnection);
        connect(worker, &ProcessingWorker::pointCloudReady, tcpPointCloudServer_, &TcpPointCloudServer::broadcastFrame, Qt::QueuedConnection);
        // 采集：点云数据按时间戳喂给采集管理器，与 frameProcessed 配对
        if (recorder_) {
            connect(worker, &ProcessingWorker::pointCloudReady, recorder_, &RecordingManager::onPointCloudReady, Qt::QueuedConnection);
        }
        // 3D 点云显示：帧到达即刷新（视图内部按 RadarPose 做本地->全局坐标映射）
        connect(worker, &ProcessingWorker::pointCloudReady, pointCloudView_, &PointCloud3DView::updatePointCloud, Qt::QueuedConnection);
        thread->start();
        processThreads_.push_back(thread);
        processingWorkers_.push_back(worker);
    }
    logMessage(QStringLiteral("Processing workers started: %1").arg(processingWorkers_.size()));
    // worker 默认开着 CFAR，界面复选框默认不勾（低配机优先），这里对齐一次
    onCfarToggled(cfarCheck_ && cfarCheck_->isChecked());
    if (LogManager::instance().isOpen()) {
        logMessage(QStringLiteral("本次运行日志: %1").arg(LogManager::instance().filePath()));
    } else {
        logMessage(QStringLiteral("警告: 日志文件创建失败，本次运行只在界面显示"));
    }
    // 点云发布默认关闭（见 buildUi 里的 Publish Cloud 复选框）：
    // 没有客户端时 broadcastFrame 本来就会提前返回，但监听端口和界面上的
    // 状态更新仍然是白付的；现场用不到 TCP 输出时干脆不开。
    tcpPublishEnabled_ = tcpPublishCheck_ && tcpPublishCheck_->isChecked();
    if (tcpPublishEnabled_) {
        emit startTcpServer(9000);
    }
    updateTcpStatus();

    dataProcessTimer_ = new QTimer(this);
    connect(dataProcessTimer_, &QTimer::timeout, this, &MainWindow::sendNextDataChunk);

    // ---- 摄像头同步 ----
    cameraSync_ = new CameraSyncController(this);
    connect(cameraSync_, &CameraSyncController::cameraError,
            this, &MainWindow::onCameraError);
    connect(cameraSync_, &CameraSyncController::cameraInfo, this, [this](const QString &text) {
        logMessage(QStringLiteral("[Camera] %1").arg(text));
    });
    // live 回退直通的刷新间隔：面板缩放一帧只要 ~0.5ms，66ms(~15fps) 足够流畅
    cameraLiveTimer_.setInterval(66);
    connect(&cameraLiveTimer_, &QTimer::timeout, this, [this]() {
        // 雷达帧超过 2 秒没来（未启动 / Stop / 串口断开）→ 退化为实时直通显示。
        // onFrameProcessed 每次同步刷新都会更新 lastSyncDisplayTsMs_，
        // 雷达数据恢复时 radarStale 自动变 false，切回同步模式。
        if (!cameraSync_ || !cameraSync_->isRunning()) {
            return;
        }
        const bool radarStale =
            (lastSyncDisplayTsMs_ == 0)
            || (QDateTime::currentMSecsSinceEpoch() - lastSyncDisplayTsMs_ > 2000);
        if (radarStale) {
            qint64 ts = 0;
            const QImage img = cameraSync_->latestFrame(&ts);
            if (!img.isNull()) {
                cameraLabel_->setPixmap(QPixmap::fromImage(img).scaled(
                    cameraLabel_->size(), Qt::KeepAspectRatio, Qt::FastTransformation));
                cameraStatusLabel_->setText(QStringLiteral("Cam: live"));
            }
        }
    });
    cameraLiveTimer_.start();

    refreshPorts();
    refreshCameraList();
    connectButton_->setEnabled(true);
    disconnectButton_->setEnabled(false);
    processDataButton_->setEnabled(false);
}

MainWindow::~MainWindow()
{
    // 串口线程先收尾：close() 需要 blocking 投递到串口线程执行，
    // 必须在 quit() 之前调用；之后 finished→deleteLater 释放 SerialManager。
    if (serialManager_) {
        serialManager_->close();
    }
    if (serialThread_) {
        serialThread_->quit();
        serialThread_->wait();
    }
    serialManager_ = nullptr;

    if (tcpPointCloudServer_ && tcpThread_.isRunning()) {
        QMetaObject::invokeMethod(tcpPointCloudServer_, "stop", Qt::BlockingQueuedConnection);
        tcpThread_.quit();
        tcpThread_.wait();
    }

    parseThread_.quit();
    parseThread_.wait();

    for (QThread *thread : processThreads_) {
        thread->quit();
    }
    for (QThread *thread : processThreads_) {
        thread->wait();
    }

    parseWorker_ = nullptr;
    tcpPointCloudServer_ = nullptr;
    processingWorkers_.clear();
    processThreads_.clear();
}

void MainWindow::buildUi()
{
    setWindowTitle(QStringLiteral("Radar Realtime Detection System"));
    resize(1300, 650);

    auto *center = new QWidget(this);
    auto *root = new QVBoxLayout(center);

    auto *serialLayout = new QHBoxLayout();
    portCombo_ = new QComboBox(center);
    baudCombo_ = new QComboBox(center);
    baudCombo_->addItems({QStringLiteral("115200"), QStringLiteral("256000"), QStringLiteral("460800"), QStringLiteral("921600")});
    // 官方上位机固定用 256000 打开雷达串口（LogFile_2026_11_10_19_29_24.txt）。
    // USB CDC 口会忽略波特率，但普通串口必须一致，默认对齐官方。
    baudCombo_->setCurrentText(QStringLiteral("256000"));

    refreshButton_ = new QPushButton(QStringLiteral("Refresh Ports"), center);
    connectButton_ = new QPushButton(QStringLiteral("Connect"), center);
    disconnectButton_ = new QPushButton(QStringLiteral("Disconnect"), center);

    serialLayout->addWidget(new QLabel(QStringLiteral("Port:"), center));
    serialLayout->addWidget(portCombo_);
    serialLayout->addWidget(new QLabel(QStringLiteral("Baud:"), center));
    serialLayout->addWidget(baudCombo_);
    serialLayout->addWidget(refreshButton_);
    serialLayout->addWidget(connectButton_);
    serialLayout->addWidget(disconnectButton_);
    root->addLayout(serialLayout);

    auto *cmdLayout = new QHBoxLayout();
    officialConfigButton_ = new QPushButton(QStringLiteral("Official Config (一键配置)"), center);
    loadCmdButton_ = new QPushButton(QStringLiteral("Load Commands(.txt)"), center);
    sendSequenceButton_ = new QPushButton(QStringLiteral("Send Sequence (ACK)"), center);
    sendCmdButton_ = new QPushButton(QStringLiteral("Send Selected"), center);
    stopCmdButton_ = new QPushButton(QStringLiteral("Stop Radar"), center);
    continueCmdButton_ = new QPushButton(QStringLiteral("Continue Radar"), center);
    loadDataButton_ = new QPushButton(QStringLiteral("Load Data(.dat)"), center);
    processDataButton_ = new QPushButton(QStringLiteral("Process Data"), center);
    commandList_ = new QListWidget(center);
    cmdLayout->addWidget(officialConfigButton_);
    cmdLayout->addWidget(loadCmdButton_);
    cmdLayout->addWidget(sendSequenceButton_);
    cmdLayout->addWidget(sendCmdButton_);
    cmdLayout->addWidget(stopCmdButton_);
    cmdLayout->addWidget(continueCmdButton_);
    cmdLayout->addWidget(loadDataButton_);
    cmdLayout->addWidget(processDataButton_);
    root->addLayout(cmdLayout);
    root->addWidget(commandList_);

    auto *rateLayout = new QHBoxLayout();
    rxRateLabel_ = new QLabel(QStringLiteral("RX Rate: 0 B/s"), center);
    processRateLabel_ = new QLabel(QStringLiteral("Process Rate: 0 frame/s"), center);
    pointsLabel_ = new QLabel(QStringLiteral("Last Frame Points: 0"), center);
    tcpStatusLabel_ = new QLabel(QStringLiteral("TCP: off"), center);
    currentFrameLabel_ = new QLabel(QStringLiteral("Current Frame: -"), center);
    // 点云发布默认关闭：默认不监听端口、不做 JSON 序列化。需要对接外部
    // 程序（每帧一行 JSON）时勾上即可，勾选后才启动监听。
    tcpPublishCheck_ = new QCheckBox(QStringLiteral("Publish Cloud (TCP)"), center);
    tcpPublishCheck_->setChecked(false);
    tcpPublishCheck_->setToolTip(QStringLiteral(
        "开启后在本机 9000 端口发布每帧点云（一行 JSON）。\n"
        "低配机器建议保持关闭：不监听、不序列化，省 CPU。"));
    connect(tcpPublishCheck_, &QCheckBox::toggled, this, &MainWindow::onTcpPublishToggled);
    // 低配模式：交给用户在目标机上按需开启，默认保持完整处理能力。
    lowSpecCheck_ = new QCheckBox(QStringLiteral("Low-spec mode"), center);
    lowSpecCheck_->setChecked(false);
    lowSpecCheck_->setToolTip(QStringLiteral(
        "低配机器卡顿时勾选：\n"
        "· 隔帧处理（每 2 帧只处理 1 帧，CPU 减半）\n"
        "· RD / 点云画面刷新降到 5 Hz\n"
        "录制期间自动恢复全帧处理，不影响采集数据完整性。"));
    connect(lowSpecCheck_, &QCheckBox::toggled, this, &MainWindow::onLowSpecToggled);
    // CFAR + 点云总开关：默认关闭 —— 这是低配机卡顿时最有效的开关。
    // 关闭后处理链只跑到 RD 谱图（距离/多普勒 FFT，约 7 ms/帧），
    // CFAR 检测（约 26 ms）与 DOA 空间谱搜索（约 30 ms）整段跳过，
    // 3D 视图隐藏，采集也不再产生 points.jsonl。
    cfarCheck_ = new QCheckBox(QStringLiteral("CFAR + Point Cloud"), center);
    cfarCheck_->setChecked(false);
    cfarCheck_->setToolTip(QStringLiteral(
        "勾选：做 CFAR 检测 + DOA 测角 + 3D 点云，并随采集保存 points.jsonl。\n"
        "不勾选（默认）：只算到 RD 谱图，界面只显示摄像头画面与 RD Map，\n"
        "采集只保存 video.avi 与 huawei.dat —— 低配机器建议不勾。"));
    connect(cfarCheck_, &QCheckBox::toggled, this, &MainWindow::onCfarToggled);
    rateLayout->addWidget(rxRateLabel_);
    rateLayout->addWidget(processRateLabel_);
    rateLayout->addWidget(pointsLabel_);
    rateLayout->addWidget(cfarCheck_);
    rateLayout->addWidget(tcpStatusLabel_);
    rateLayout->addWidget(currentFrameLabel_);
    rateLayout->addWidget(tcpPublishCheck_);
    rateLayout->addWidget(lowSpecCheck_);
    root->addLayout(rateLayout);

    auto *vizLayout = new QHBoxLayout();
    vizLayout->setContentsMargins(0, 0, 0, 0);
    vizLayout->setSpacing(6);
    // 显示区从左到右：视频、RD Map、3D 点云。
    //
    // 三个面板必须同高：以前两个 QLabel 用 setFixedSize(384,384) 把高度钉死，
    // 而 3D 视图是 stretch 1 的伸缩项，会吃掉可视区的全部高度，结果点云窗口
    // 比另外两个高一截。现在只锁宽度（384，横向不跳），高度交给布局统一分配，
    // 三者始终等高，窗口拉大时一起变大。
    //
    // 纵向策略用 Ignored 而不是 Expanding：QLabel 显示 pixmap 后 sizeHint 会变成
    // 图像尺寸，Expanding 会让 sizeHint 参与布局最小尺寸计算，图像跟着面板变大
    // → sizeHint 再变大，窗口最小高度被一步步顶上去（开关摄像头时窗口跳变的
    // 老毛病）。Ignored 让 QLabel 的尺寸意见完全失效，高度只由下面的
    // kPanelMinHeight 兜底，而拉伸时它照样分到整行高度。
    //
    // 三者共用一个下限：默认 1300x650 窗口下可视区正好分到下限高度（与改造前
    // 384 的观感一致），窗口放大时再一起长高。
    constexpr int kPanelMinHeight = 384;

    cameraLabel_ = new QLabel(center);
    cameraLabel_->setFixedWidth(384);
    cameraLabel_->setMinimumHeight(kPanelMinHeight);
    cameraLabel_->setSizePolicy(QSizePolicy::Fixed, QSizePolicy::Ignored);
    cameraLabel_->setAlignment(Qt::AlignCenter);
    cameraLabel_->setStyleSheet(QStringLiteral("background:#fff; color:#bbb; border:1px solid #cac9c9;"));
    cameraLabel_->setText(QStringLiteral("Camera (synced)"));
    vizLayout->addWidget(cameraLabel_);

    rdMapLabel_ = new QLabel(center);
    rdMapLabel_->setFixedWidth(384);
    rdMapLabel_->setMinimumHeight(kPanelMinHeight);
    rdMapLabel_->setSizePolicy(QSizePolicy::Fixed, QSizePolicy::Ignored);
    rdMapLabel_->setAlignment(Qt::AlignCenter);
    rdMapLabel_->setStyleSheet(QStringLiteral("background:#fff; color:#bbb; border:1px solid #cac9c9;"));
    rdMapLabel_->setText(QStringLiteral("RD Map"));
    vizLayout->addWidget(rdMapLabel_);

    // 3D 点云视图（Q3DScatter）：pointCloudReady 直达；显示时经 RadarPose
    // 把雷达本地坐标映射到全局坐标（config/radar_pose.json），红色标记雷达位置。
    // 最小高度与左右两个面板取同一个值，避免它自己把可视区顶得比旁边高。
    //
    // CFAR 关闭时它会被隐藏，改由下面这块说明面板占位：Q3DScatter 依赖
    // OpenGL，低配机往往只有软件光栅化，连场景都不建才是最省的做法。
    cloudPlaceholder_ = new QLabel(center);
    cloudPlaceholder_->setMinimumHeight(kPanelMinHeight);
    cloudPlaceholder_->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Ignored);
    cloudPlaceholder_->setAlignment(Qt::AlignCenter);
    cloudPlaceholder_->setStyleSheet(
        QStringLiteral("background:#fafafa; color:#8a8a8a; border:1px dashed #cac9c9;"));
    cloudPlaceholder_->setText(QStringLiteral(
        "3D 点云已关闭\n\n勾选顶部 “CFAR + Point Cloud” 后显示\n"
        "（关闭时不做 CFAR 检测与 DOA 测角，只保留视频与 RD Map）"));
    vizLayout->addWidget(cloudPlaceholder_, 1);
    pointCloudView_ = new PointCloud3DView(center);
    pointCloudView_->setMinimumHeight(kPanelMinHeight);
    pointCloudView_->setVisible(false); // 与 cfarCheck_ 的默认状态（不勾选）一致
    vizLayout->addWidget(pointCloudView_, 1);
    root->addLayout(vizLayout, 1);

    auto *cameraLayout = new QHBoxLayout();
    cameraLayout->addWidget(new QLabel(QStringLiteral("Camera:"), center));
    cameraCombo_ = new QComboBox(center);
    cameraStartButton_ = new QPushButton(QStringLiteral("Start Camera"), center);
    cameraStatusLabel_ = new QLabel(QStringLiteral("Cam: off"), center);
    cameraLayout->addWidget(cameraCombo_);
    cameraLayout->addWidget(cameraStartButton_);
    cameraLayout->addWidget(cameraStatusLabel_);
    cameraLayout->addStretch();

    captureSecondsSpin_ = new QSpinBox(center);
    captureSecondsSpin_->setRange(1, 3600);
    captureSecondsSpin_->setValue(5);
    captureSecondsSpin_->setSuffix(QStringLiteral(" s"));
    recordButton_ = new QPushButton(QStringLiteral("Record"), center);
    recCountdownLabel_ = new QLabel(QStringLiteral("--"), center);
    recCountdownLabel_->setMinimumWidth(58);
    recCountdownLabel_->setAlignment(Qt::AlignCenter);
    recCountdownLabel_->setStyleSheet(
        QStringLiteral("color:#2c3e50; font-weight:bold; font-size:20px;"));
    speechCheck_ = new QCheckBox(QStringLiteral("Voice"), center);
    speechCheck_->setChecked(true);
    speechCheck_->setToolTip(QStringLiteral("采集时语音播报倒计时（最后 5 秒逐秒报数，长采集每 10 秒报一次）"));
    recStatusLabel_ = new QLabel(QStringLiteral("REC: off"), center);
    cameraLayout->addWidget(new QLabel(QStringLiteral("Capture:"), center));
    cameraLayout->addWidget(captureSecondsSpin_);
    cameraLayout->addWidget(recordButton_);
    cameraLayout->addWidget(recCountdownLabel_);
    cameraLayout->addWidget(recStatusLabel_);
    cameraLayout->addWidget(speechCheck_);
    root->addLayout(cameraLayout);

    logText_ = new QTextEdit(center);
    logText_->setReadOnly(true);
    root->addWidget(logText_);

    setCentralWidget(center);
}

void MainWindow::refreshPorts()
{
    const QString previous = portCombo_->currentText();
    portCombo_->clear();

    for (const QSerialPortInfo &info : QSerialPortInfo::availablePorts()) {
        portCombo_->addItem(info.portName());
    }

    const int idx = portCombo_->findText(previous);
    if (idx >= 0) {
        portCombo_->setCurrentIndex(idx);
    }
}

void MainWindow::onConnectClicked()
{
    if (portCombo_->currentText().isEmpty()) {
        QMessageBox::warning(this, QStringLiteral("No Port"), QStringLiteral("Please select a serial port."));
        return;
    }

    QString err;
    if (!serialManager_->open(portCombo_->currentText(), baudCombo_->currentText().toInt(), &err)) {
        QMessageBox::critical(this, QStringLiteral("Open Failed"), err);
        return;
    }

    logMessage(QStringLiteral("Serial opened: %1 @ %2")
                   .arg(portCombo_->currentText())
                   .arg(baudCombo_->currentText()));
    // 新一次连接可能换了雷达/换了配置，之前学到的帧长一律作废。
    QMetaObject::invokeMethod(parseWorker_, "resetParser", Qt::QueuedConnection);
}

void MainWindow::onDisconnectClicked()
{
    commandSequencer_.abort();
    setSerialLowLatency(false);
    serialManager_->close();
    logMessage(QStringLiteral("Serial closed."));
}

void MainWindow::loadCommandsFromFile()
{
    const QString filePath = QFileDialog::getOpenFileName(this, QStringLiteral("Open Command File"), QString(), QStringLiteral("Text File (*.txt)"));
    if (filePath.isEmpty()) {
        return;
    }
    loadCommandFile(filePath);
}

bool MainWindow::loadCommandFile(const QString &filePath)
{
    QFile file(filePath);
    if (!file.open(QIODevice::ReadOnly | QIODevice::Text)) {
        QMessageBox::critical(this, QStringLiteral("Open File Failed"), file.errorString());
        return false;
    }

    commandList_->clear();
    pendingCommands_.clear();
    commandSequencer_.abort();
    setSerialLowLatency(false);
    int hexCount = 0;
    int textCount = 0;
    int frameCount = 0;
    int pendingDelayMs = 0;
    int delayCount = 0;
    while (!file.atEnd()) {
        QString line = QString::fromUtf8(file.readLine()).trimmed();
        if (line.isEmpty()) {
            continue;
        }

        // #delay <ms>：下一条命令发送前等待 <ms> 毫秒。
        // 官方流程在校准寄存器写完后有 ~125ms 的寄存器生效等待（commond_official.txt 已标注），
        // 其余命令 0-1ms 连发；用 per-item 标注而不是全局放慢，避免整个序列被拖慢。
        if (line.startsWith(QStringLiteral("#delay"))) {
            bool okNum = false;
            const int ms = line.mid(6).trimmed().toInt(&okNum);
            if (okNum && ms >= 0) {
                pendingDelayMs = ms;
                ++delayCount;
            }
            continue;
        }

        if (line.startsWith('#')) {
            continue;
        }

        const int commentPos = line.indexOf('#');
        if (commentPos >= 0) {
            line = line.left(commentPos).trimmed();
            if (line.isEmpty()) {
                continue;
            }
        }

        QString hexCandidate = line;
        hexCandidate.remove(QRegularExpression(QStringLiteral("0[xX]")));
        hexCandidate.remove(QRegularExpression(QStringLiteral("[\\s,;:_-]")));
        static const QRegularExpression hexLine(QStringLiteral("^[0-9A-Fa-f]+$"));

        QByteArray raw;
        if (!hexCandidate.isEmpty() &&
            (hexCandidate.size() % 2) == 0 &&
            hexLine.match(hexCandidate).hasMatch()) {
            raw = QByteArray::fromHex(hexCandidate.toUtf8());
            ++hexCount;
        } else {
            raw = line.toUtf8();
            if (!raw.endsWith('\n')) {
                raw.append('\n');
            }
            ++textCount;
        }

        auto *listItem = new QListWidgetItem(line);
        listItem->setData(Qt::UserRole, raw);
        commandList_->addItem(listItem);

        CommandSequencer::Item cmd;
        cmd.bytes = raw;
        cmd.label = describeCommandFrame(raw);
        cmd.expectAck = isRadarCommandFrame(raw);
        cmd.preDelayMs = pendingDelayMs;
        pendingDelayMs = 0;
        if (cmd.expectAck) {
            ++frameCount;
        }
        pendingCommands_.append(cmd);
    }

    logMessage(QStringLiteral("[CFG] 命令加载完成（%1），共 %2 条（命令帧 %3，文本 %4，延时标注 %5 处）；"
                              "点击 \"Send Sequence (ACK)\" 开始逐条下发")
                   .arg(QDir::toNativeSeparators(filePath))
                   .arg(pendingCommands_.size())
                   .arg(frameCount)
                   .arg(textCount)
                   .arg(delayCount));
    Q_UNUSED(hexCount)
    return true;
}

void MainWindow::sendSelectedCommand()
{
    if (!serialManager_->isOpen()) {
        QMessageBox::warning(this, QStringLiteral("Serial Not Open"), QStringLiteral("Please connect serial first."));
        return;
    }

    auto *item = commandList_->currentItem();
    if (!item) {
        QMessageBox::information(this, QStringLiteral("No Command Selected"), QStringLiteral("Please select one command to send."));
        return;
    }

    QString err;
    const QByteArray bytes = item->data(Qt::UserRole).toByteArray();
    if (!serialManager_->sendBytes(bytes, &err)) {
        QMessageBox::critical(this, QStringLiteral("Send Failed"), err);
        return;
    }
    logMessage(QStringLiteral("[Serial] 发送数据: %1 bytes").arg(bytes.size()));
}
void MainWindow::stopRadar()
{
    if (!serialManager_->isOpen()) {
        QMessageBox::warning(this, QStringLiteral("Serial Not Open"), QStringLiteral("Please connect serial first."));
        return;
    }

    // 单条也走锁步序列：官方日志里 OpenCmdMode 第一次经常被数据流冲掉，
    // 盲发会以为已经停下，实际雷达还在推流。
    CommandSequencer::Item item;
    item.bytes = QByteArray::fromHex("FD FC FB FA 04 00 FF 00 02 00 04 03 02 01");
    item.label = QStringLiteral("OpenCmdMode (停止雷达)");
    item.expectAck = true;
    commandSequencer_.start({item});
}
void MainWindow::continueRadar()
{
    if (!serialManager_->isOpen()) {
        QMessageBox::warning(this, QStringLiteral("Serial Not Open"), QStringLiteral("Please connect serial first."));
        return;
    }

    CommandSequencer::Item item;
    item.bytes = QByteArray::fromHex("FD FC FB FA 02 00 FE 00 04 03 02 01");
    item.label = QStringLiteral("CloseCmdMode (继续雷达)");
    item.expectAck = true;
    commandSequencer_.start({item});
}
void MainWindow::loadDataFile()
{
    const QString filePath = QFileDialog::getOpenFileName(this, QStringLiteral("Open Data File"), QString(), QStringLiteral("Data File (*.dat)"));
    if (filePath.isEmpty()) {
        return;
    }

    QFile file(filePath);
    if (!file.open(QIODevice::ReadOnly)) {
        QMessageBox::critical(this, QStringLiteral("Open File Failed"), file.errorString());
        return;
    }

    loadedData_ = file.readAll();
    file.close();

    if (loadedData_.isEmpty()) {
        QMessageBox::warning(this, QStringLiteral("Empty File"), QStringLiteral("The selected file is empty."));
        return;
    }

    // 如果串口已连接，先断开以避免冲突
    if (serialManager_->isOpen()) {
        serialManager_->close();
        logMessage(QStringLiteral("Serial port closed for file processing"));
    }

    dataSendPos_ = 0;
    logMessage(QStringLiteral("Loaded data file: %1 (%2 bytes)").arg(filePath).arg(loadedData_.size()));
    logMessage(QStringLiteral("Click 'Process Data' to start processing at controlled speed"));

    // 启用处理按钮
    processDataButton_->setEnabled(true);
}
void MainWindow::processLoadedData()
{
    if (loadedData_.isEmpty()) {
        QMessageBox::warning(this, QStringLiteral("No Data"), QStringLiteral("Please load a data file first."));
        return;
    }

    if (!dataProcessTimer_->isActive()) {
        // 开始处理：复位解析器清掉上次的半帧；帧长固定 3072，无需重新学习。
        dataSendPos_ = 0;
        QMetaObject::invokeMethod(parseWorker_, "resetParser", Qt::QueuedConnection);
        logMessage(QStringLiteral("Starting controlled data processing... (parser reset, fixed frame length %1 chirps)")
                       .arg(RadarProtocol::kChirpsPerFrame));
        dataProcessTimer_->start(10); // 10ms间隔
        processDataButton_->setText(QStringLiteral("Stop Processing"));
    } else {
        // 停止处理
        dataProcessTimer_->stop();
        logMessage(QStringLiteral("Data processing stopped"));
        processDataButton_->setText(QStringLiteral("Process Data"));
    }
}
void MainWindow::sendNextDataChunk()
{
    if (dataSendPos_ >= loadedData_.size()) {
        // 数据发送完成
        dataProcessTimer_->stop();
        logMessage(QStringLiteral("Data processing completed"));
        processDataButton_->setText(QStringLiteral("Process Data"));
        processDataButton_->setEnabled(false);
        loadedData_.clear();
        return;
    }

    const int chunkSize = 12*1024*10;
    const int remaining = loadedData_.size() - dataSendPos_;
    const int sendSize = qMin(chunkSize, remaining);
    const QByteArray chunk = loadedData_.mid(dataSendPos_, sendSize);
    dataSendPos_ += sendSize;

    emit rawDataArrived(chunk, {});
}
void MainWindow::onSerialDataReceived(const QByteArray &data)
{
    rxBytesThisSecond_ += data.size();
    // 只有启动时带 --log-serial 才逐字节落盘，否则推流会迅速把日志撑大
    LogManager::instance().writeHex(QStringLiteral("RX"), data);
    // 采集：串口原始字节流式写盘（含命令 ACK 字节，回放时解析器会自动重同步）
    if (recorder_ && recorder_->isRecording()) {
        recorder_->onRawSerial(data);
    }
    // 先让命令序列挑走 ACK 帧；雷达数据帧（ICLH）不会被识别为响应，继续交给解析器。
    // 解析数据本身由 SerialManager::dataReceived 直连 ParseWorker 投递（见构造函数），
    // 这里只做统计、落盘转发和 ACK 匹配，主线程不再担任数据中转。
    commandSequencer_.onBytesReceived(data);
}

void MainWindow::onSerialError(const QString &errorText)
{
    logMessage(QStringLiteral("Serial error: %1").arg(errorText));
}

void MainWindow::updateRates()
{
    const double rxMbps = static_cast<double>(rxBytesThisSecond_) / 1024.0 / 1024.0;
    rxRateLabel_->setText(QStringLiteral("RX Rate: %1 MB/s").arg(rxMbps, 0, 'f', 3));
    processRateLabel_->setText(QStringLiteral("Process Rate: %1 frame/s (parser: %2)")
                                   .arg(framesThisSecond_)
                                   .arg(parserFps_, 0, 'f', 2));
    pointsLabel_->setText(cfarEnabled_
                              ? QStringLiteral("Last Frame Points: %1").arg(lastFramePointCount_)
                              : QStringLiteral("Last Frame Points: - (CFAR off)"));
    // 帧计数改由这里驱动：TCP 发布默认关闭后，原来挂在 frameSent 上的
    // "Current Frame" 就再也不动了（没有客户端时不会发帧）。
    currentFrameLabel_->setText(QStringLiteral("Current Frame: %1").arg(processedFrameCount_));

    rxBytesThisSecond_ = 0;
    framesThisSecond_ = 0;
}

void MainWindow::startCommandSequence()
{
    if (!serialManager_->isOpen()) {
        QMessageBox::warning(this, QStringLiteral("Serial Not Open"),
                             QStringLiteral("请先打开串口再下发配置。"));
        return;
    }
    if (pendingCommands_.isEmpty()) {
        QMessageBox::information(this, QStringLiteral("No Commands"),
                                 QStringLiteral("请先加载命令文件。"));
        return;
    }
    for (int i = 0; i < commandList_->count() && i < pendingCommands_.size(); ++i) {
        if (QListWidgetItem *item = commandList_->item(i)) {
            item->setText(QStringLiteral("%1. %2").arg(i + 1).arg(
                QString::fromLatin1(pendingCommands_.at(i).bytes.toHex(' ').toUpper())));
        }
    }
    commandSequencer_.start(pendingCommands_);
}

void MainWindow::startOfficialConfig()
{
    if (!serialManager_->isOpen()) {
        QMessageBox::warning(this, QStringLiteral("Serial Not Open"),
                             QStringLiteral("请先打开串口，再执行一键配置。"));
        return;
    }

    // commond_official.txt 由官方上位机日志逐帧提取（含 #delay 时序标注），
    // 构建时复制到运行目录；找不到时再退回源码目录 commond/。
    const QString exeDir = QCoreApplication::applicationDirPath();
    QStringList candidates;
    candidates << QDir(exeDir).filePath(QStringLiteral("commond_official.txt"))
               << QDir(exeDir).filePath(QStringLiteral("commond/commond_official.txt"));
    QString path;
    for (const QString &candidate : candidates) {
        if (QFile::exists(candidate)) {
            path = candidate;
            break;
        }
    }
    if (path.isEmpty()) {
        QMessageBox::critical(this, QStringLiteral("Config File Missing"),
                              QStringLiteral("未找到 commond_official.txt（官方完整配置序列），"
                                             "请把它放到程序目录后重试。"));
        return;
    }

    if (!loadCommandFile(path)) {
        return;
    }
    logMessage(QStringLiteral("[CFG] 一键配置：使用官方完整序列（7 阶段：命令模式 -> 芯片/接口初始化 -> "
                              "通道/设备信息 -> 环境寄存器 -> 校准寄存器(含125ms生效等待) -> "
                              "停止/配置寄存器 -> 数据传输启动）"));
    startCommandSequence();
}

void MainWindow::onCommandItemStarted(int index, const QString &label)
{
    if (QListWidgetItem *item = commandList_->item(index)) {
        commandList_->setCurrentItem(item);
        item->setBackground(QColor(255, 245, 200));
    }
    logMessage(QStringLiteral("[CFG] -> #%1 %2").arg(index + 1).arg(label));
}

void MainWindow::setSerialLowLatency(bool on)
{
    if (serialLowLatency_ == on) {
        return;
    }
    serialLowLatency_ = on;
    if (serialManager_) {
        serialManager_->setLowLatency(on);
    }
}

void MainWindow::onCommandItemFinished(int index, bool ok, int status, int retries)
{
    if (QListWidgetItem *item = commandList_->item(index)) {
        item->setBackground(ok ? QColor(226, 246, 226) : QColor(255, 225, 225));
        const QString prefix = ok ? QStringLiteral("[OK] ") : QStringLiteral("[FAIL] ");
        QString text = item->text();
        if (text.startsWith(QStringLiteral("[OK] ")) || text.startsWith(QStringLiteral("[FAIL] "))) {
            text = text.mid(text.indexOf(' ')).trimmed();
        }
        item->setText(prefix + text);
    }
    if (ok) {
        logMessage(QStringLiteral("[CFG] <- ACK #%1%2")
                       .arg(index + 1)
                       .arg(retries > 0 ? QStringLiteral("（重试 %1 次）").arg(retries) : QString()));
    } else {
        logMessage(QStringLiteral("[CFG] <- #%1 %2")
                       .arg(index + 1)
                       .arg(status >= 0 ? QStringLiteral("错误码 0x%1").arg(status, 2, 16, QLatin1Char('0'))
                                        : QStringLiteral("无响应，已跳过")));
    }
}

void MainWindow::logMessage(const QString &message)
{
    // 落文件 + 显示界面，两件事由 LogManager 一次完成
    LogManager::instance().write(QStringLiteral("APP"), message);
}

void MainWindow::onFrameProcessed(int pointCount, const QImage &rdImage, qint64 frameTimestampMs)
{
    ++framesThisSecond_;
    ++processedFrameCount_;
    lastFramePointCount_ = pointCount;
    // 帧计数不再在这里 setText：每帧一次 QString 格式化 + 标签排版 + 重绘，
    // 10~15 帧/秒全花在主线程上，而人眼根本看不出 1 Hz 与 15 Hz 的差别。
    // 改由 updateRates() 以 1 Hz 刷新（processedFrameCount_ 仍在逐帧累加）。
    // 界面渲染节流：低配机上每帧都做 QPixmap::fromImage + scaled 会直接把
    // GUI 线程占满（缩放一次就是上百万像素的重采样），而人眼对 10 Hz 以上
    // 的变化并不敏感。这里按最小间隔丢弃中间帧，只影响显示，不影响
    // 点云发布、录制与统计。
    const qint64 nowMs = QDateTime::currentMSecsSinceEpoch();
    const bool allowUiUpdate = (nowMs - lastUiPaintMs_) >= uiPaintIntervalMs_;
    if (allowUiUpdate) {
        lastUiPaintMs_ = nowMs;
        if (!rdImage.isNull()) {
            rdMapLabel_->setPixmap(QPixmap::fromImage(rdImage).scaled(
                rdMapLabel_->size(), Qt::KeepAspectRatio, Qt::FastTransformation));
        }
    }
    // 点云不再走 2D 渲染图：pointCloudReady 已直连 PointCloud3DView，
    // 显示时按 config/radar_pose.json 的位姿把本地坐标映射到全局坐标

    // ---- 摄像头同步显示 ----
    // frameTimestampMs 是雷达帧完整到达串口时的墙钟时刻。此时该帧已经过
    // 解析 + DSP（几十到几百毫秒的管线延迟），而摄像头缓冲里保存着同一
    // 时刻轴上的历史画面 —— 直接取最近邻即可与雷达帧对齐。
    QImage camImage;
    QByteArray camJpeg;
    QSize camJpegSize;
    bool hasCam = false;
    qint64 camOffsetMs = 0;
    if (cameraSync_ && cameraSync_->isRunning()) {
        camImage = cameraSync_->frameNearest(frameTimestampMs, &camOffsetMs,
                                              &camJpeg, &camJpegSize);
        if (!camImage.isNull()) {
            hasCam = true;
            // 预览同样按节流间隔刷新：1080p 帧缩放到控件尺寸是本函数里
            // 最贵的一步，而录制用的仍是同一帧的原始 JPEG，清晰度不受影响。
            if (allowUiUpdate) {
                cameraLabel_->setPixmap(QPixmap::fromImage(camImage).scaled(
                    cameraLabel_->size(), Qt::KeepAspectRatio, Qt::FastTransformation));
                cameraStatusLabel_->setText(
                    QStringLiteral("Cam: sync Δ%1ms (buf %2)")
                        .arg(camOffsetMs >= 0 ? QStringLiteral("+") + QString::number(camOffsetMs)
                                              : QString::number(camOffsetMs))
                        .arg(cameraSync_->bufferedCount()));
            }
            lastSyncDisplayTsMs_ = QDateTime::currentMSecsSinceEpoch();
            cameraSyncedMode_ = true;
        }
    }
    lastRadarFrameTsMs_ = frameTimestampMs;

    // ---- 采集：把该帧完整数据（点云/对齐视频）打包送写线程 ----
    if (recorder_ && recorder_->isRecording()) {
        recorder_->onRadarFrameProcessed(pointCount, frameTimestampMs,
                                        camJpeg, camJpegSize.width(), camJpegSize.height(),
                                        hasCam, camOffsetMs);
    }
}

void MainWindow::onFrameParsed(const RadarFrame &frame)
{
    if (processingWorkers_.isEmpty()) {
        return;
    }
    // 低配模式隔帧处理：每 2 帧只处理 1 帧，DSP 负载直接减半。
    // 录制期间必须全帧，否则 points.jsonl / huawei_timestamps.csv 会缺帧，所以
    // 这里以 isRecording() 为准自动恢复全量处理。
    if (lowSpecMode_ && !(recorder_ && recorder_->isRecording())) {
        if ((frameSkipCounter_++ & 1) != 0) {
            return;
        }
    }
    ProcessingWorker *worker = processingWorkers_[nextProcessWorkerIndex_];
    nextProcessWorkerIndex_ = (nextProcessWorkerIndex_ + 1) % processingWorkers_.size();
    QMetaObject::invokeMethod(worker, "enqueueFrame", Qt::QueuedConnection, Q_ARG(RadarFrame, frame));
}

void MainWindow::refreshCameraList()
{
    const QString previous = cameraCombo_->currentText();
    cameraCombo_->clear();
    const QStringList names = CameraSyncController::cameraNames();
    cameraCombo_->addItems(names);
    if (names.isEmpty()) {
        cameraCombo_->addItem(QStringLiteral("(no camera)"));
        cameraStartButton_->setEnabled(false);
    } else {
        cameraStartButton_->setEnabled(true);
        const int idx = cameraCombo_->findText(previous);
        if (idx >= 0) {
            cameraCombo_->setCurrentIndex(idx);
        }
    }
}

void MainWindow::onCameraStartClicked()
{
    if (cameraSync_->isRunning()) {
        cameraSync_->stop();
        cameraStartButton_->setText(QStringLiteral("Start Camera"));
        cameraStatusLabel_->setText(QStringLiteral("Cam: off"));
        cameraLabel_->setText(QStringLiteral("Camera (synced)"));
        cameraSyncedMode_ = false;
        logMessage(QStringLiteral("[Camera] 摄像头已停止"));
        return;
    }

    refreshCameraList(); // 热插拔后重枚举
    const int idx = cameraCombo_->currentIndex();
    if (cameraSync_->start(idx)) {
        cameraStartButton_->setText(QStringLiteral("Stop Camera"));
        cameraStatusLabel_->setText(QStringLiteral("Cam: starting..."));
        logMessage(QStringLiteral("[Camera] 摄像头已启动: %1，实际格式: %2（缓冲保留 5 s，"
                                  "雷达帧到达后按采集时间自动对齐）")
                       .arg(cameraCombo_->currentText())
                       .arg(cameraSync_->activeFormatText()));
    }
}

void MainWindow::onCameraError(const QString &text)
{
    logMessage(QStringLiteral("[Camera] 错误: %1").arg(text));
    if (cameraSync_ && !cameraSync_->isRunning()) {
        cameraStartButton_->setText(QStringLiteral("Start Camera"));
        cameraStatusLabel_->setText(QStringLiteral("Cam: error"));
    }
}

void MainWindow::onCaptureCountdown(int remainingSec, int /*totalSec*/)
{
    if (remainingSec <= 0) {
        return;
    }

    // 采集过程中只更新大字倒计时，不播报（语音只在开始/结束两个节点响）
    recCountdownLabel_->setText(QStringLiteral("%1").arg(remainingSec));
    const bool urgent = remainingSec <= 5;
    recCountdownLabel_->setStyleSheet(
        urgent ? QStringLiteral("color:#c0392b; font-weight:bold; font-size:24px;")
               : QStringLiteral("color:#2c3e50; font-weight:bold; font-size:20px;"));
}

void MainWindow::onStartRecordClicked()
{
    if (recorder_->isRecording()) {
        captureStopManual_ = true;
        logMessage(QStringLiteral("[采集] 手动提前停止，已采集内容仍然完整落盘"));
        recorder_->stop();
        return;
    }

    // 已经点了开始、正在等「开始采集」播完：再点一次等于取消
    if (pendingCaptureStart_) {
        pendingCaptureStart_ = false;
        pendingCaptureSec_ = 0;
        announcer_->stopSpeaking();
        recordButton_->setText(QStringLiteral("Record"));
        logMessage(QStringLiteral("[采集] 已取消（开始提示播报期间再次点击）"));
        return;
    }

    if (!serialManager_->isOpen()) {
        logMessage(QStringLiteral("[采集] 警告：串口未连接，本次只会保存摄像头与空数据帧"));
    }

    QStringList notes;
    notes.append(QStringLiteral("串口: %1 @ %2")
                     .arg(serialManager_->isOpen() ? portCombo_->currentText() : QStringLiteral("(未连接)"))
                     .arg(baudCombo_->currentText()));
    if (cameraSync_ && cameraSync_->isRunning()) {
        notes.append(QStringLiteral("相机格式: %1").arg(cameraSync_->activeFormatText()));
    } else {
        notes.append(QStringLiteral("相机: 未开启（本次采集无视频帧）"));
    }
    // CFAR 关闭时采集里不会有 points.jsonl，写进元信息避免下游误判"数据缺失"
    notes.append(cfarEnabled_
                     ? QStringLiteral("点云: 已开启（points.jsonl 每行一帧；video.avi 为原始分辨率 MJPEG）")
                     : QStringLiteral("点云: 已关闭（未做 CFAR/DOA，本次无 points.jsonl；"
                                      "huawei_timestamps.csv 的 pointCount 恒为 0）"));

    pendingCaptureSec_ = captureSecondsSpin_->value();
    pendingCaptureNotes_ = notes;

    // 先播「开始采集」，念完再真正开录：录音里不会混进提示语，
    // 采集时长也不会被播报时间吃掉。无语音（关闭/无音色）时立即开录。
    if (announcer_->announceStart()) {
        pendingCaptureStart_ = true;
        recordButton_->setText(QStringLiteral("Starting..."));
        logMessage(QStringLiteral("[采集] 等待「开始采集」播报结束，随后开始采集 %1 s")
                       .arg(pendingCaptureSec_));
        // 兜底：引擎异常不回调时最多等 4 s（提示语本身约 1 s），不能让采集卡住
        QTimer::singleShot(4000, this, [this]() {
            if (pendingCaptureStart_) {
                logMessage(QStringLiteral("[采集] 播报未回调，超时后直接开始采集"));
                beginCapture();
            }
        });
        return;
    }

    beginCapture();
}

void MainWindow::beginCapture()
{
    if (!pendingCaptureStart_ && pendingCaptureSec_ <= 0) {
        return;
    }
    pendingCaptureStart_ = false;
    const int seconds = pendingCaptureSec_;
    pendingCaptureSec_ = 0;

    if (recorder_->start(seconds, pendingCaptureNotes_, cfarEnabled_)) {
        recordButton_->setText(QStringLiteral("Stop Record"));
        // 只有录制期间才让摄像头线程编码原始分辨率 JPEG（合成视频用），
        // 平时每帧编码 1080p 是无谓的 CPU 开销
        if (cameraSync_) {
            cameraSync_->setRecordMode(true);
        }
    } else {
        recordButton_->setText(QStringLiteral("Record"));
    }
    pendingCaptureNotes_.clear();
}

void MainWindow::onParserSpeedUpdated(double fps)
{
    parserFps_ = fps;
}

void MainWindow::onTcpStatusChanged(bool listening, quint16 port, int clientCount, const QString &lastError)
{
    tcpListening_ = listening;
    tcpPort_ = port;
    tcpClientCount_ = clientCount;
    tcpLastError_ = lastError;
    if (tcpClientCount_ == 0) {
        currentFrameLabel_->setText(QStringLiteral("Current Frame: -"));
    }
    updateTcpStatus();
}

void MainWindow::onTcpFrameSent(qint64 sequence)
{
    // 只记录，不改 "Current Frame" 标签：标签由 onFrameProcessed 按已处理
    // 帧数驱动，关闭点云发布时也要保持跳动。
    lastSentFrameSequence_ = sequence;
}

void MainWindow::onCfarToggled(bool enabled)
{
    cfarEnabled_ = enabled;
    // 队列连接：worker 在自己的线程里按顺序处理，切换只影响之后入队的帧，
    // 不会打断正在算的那一帧（frameQueue_ 本来就只留最新一帧）。
    for (ProcessingWorker *worker : processingWorkers_) {
        QMetaObject::invokeMethod(worker, "setCfarEnabled", Qt::QueuedConnection,
                                  Q_ARG(bool, enabled));
    }
    if (pointCloudView_) {
        pointCloudView_->setVisible(enabled);
    }
    if (cloudPlaceholder_) {
        cloudPlaceholder_->setVisible(!enabled);
    }
    if (!enabled) {
        // 关掉之后 3D 视图里还留着上一帧的旧点云，容易被当成"还在算"，
        // 这里直接用空帧把场景清掉（视图同时已经隐藏）。
        if (pointCloudView_) {
            pointCloudView_->updatePointCloud(PointCloudFrame());
        }
        if (pointsLabel_) {
            pointsLabel_->setText(QStringLiteral("Last Frame Points: - (CFAR off)"));
        }
    }
    logMessage(enabled
                   ? QStringLiteral("[处理] CFAR + 点云已开启：检测 / 测角 / 3D 显示 / points.jsonl 全部恢复")
                   : QStringLiteral("[处理] CFAR + 点云已关闭：只算 RD 谱图，采集只保存视频与原始数据"));
    // points.jsonl 的开关在 start() 时就定下了，中途切换只影响下一场采集，
    // 这里明确提示，避免以为本场采集会自动补上/去掉点云文件。
    if (recorder_ && recorder_->isRecording()) {
        logMessage(QStringLiteral("[处理] 正在采集：本场采集的文件组成不随此开关改变，下次采集才生效"));
    }
}

void MainWindow::onLowSpecToggled(bool enabled)
{
    lowSpecMode_ = enabled;
    frameSkipCounter_ = 0;
    // 正常 10 Hz；低配 5 Hz。3D 场景重建同理（84ms ≈ 12 Hz → 200ms = 5 Hz）。
    uiPaintIntervalMs_ = enabled ? 200 : 100;
    if (pointCloudView_) {
        pointCloudView_->setRebuildInterval(enabled ? 200 : 80);
    }
    logMessage(enabled
                   ? QStringLiteral("低配模式已开启：隔帧处理 + 界面 5 Hz（录制期间自动恢复全帧）")
                   : QStringLiteral("低配模式已关闭：全帧处理 + 界面 10 Hz"));
}

void MainWindow::onTcpPublishToggled(bool enabled)
{
    tcpPublishEnabled_ = enabled;
    if (enabled) {
        emit startTcpServer(9000);
        logMessage(QStringLiteral("[TCP] 点云发布已开启（端口 9000）"));
    } else {
        if (tcpPointCloudServer_) {
            QMetaObject::invokeMethod(tcpPointCloudServer_, "stop", Qt::QueuedConnection);
        }
        logMessage(QStringLiteral("[TCP] 点云发布已关闭"));
    }
    updateTcpStatus();
}

void MainWindow::updateTcpStatus()
{
    if (!tcpPublishEnabled_) {
        tcpStatusLabel_->setText(QStringLiteral("TCP: off"));
        return;
    }
    if (tcpListening_) {
        tcpStatusLabel_->setText(QStringLiteral("TCP: 0.0.0.0:%1, clients=%2")
                                     .arg(tcpPort_)
                                     .arg(tcpClientCount_));
        return;
    }

    tcpStatusLabel_->setText(QStringLiteral("TCP: stopped (%1)").arg(tcpLastError_));
}
