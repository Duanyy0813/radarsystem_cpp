#include "MainWindow.h"
#include "ParseWorker.h"
#include "ProcessingWorker.h"

#include <QComboBox>
#include <QDateTime>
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
#include <QTextEdit>
#include <QtGlobal>
#include <QVBoxLayout>
#include <QWidget>

MainWindow::MainWindow(QWidget *parent)
    : QMainWindow(parent)
{
    qRegisterMetaType<RadarFrame>("RadarFrame");
    qRegisterMetaType<PointCloudFrame>("PointCloudFrame");
    buildUi();

    connect(refreshButton_, &QPushButton::clicked, this, &MainWindow::refreshPorts);
    connect(connectButton_, &QPushButton::clicked, this, &MainWindow::onConnectClicked);
    connect(disconnectButton_, &QPushButton::clicked, this, &MainWindow::onDisconnectClicked);
    connect(loadCmdButton_, &QPushButton::clicked, this, &MainWindow::loadCommandsFromFile);
    connect(sendCmdButton_, &QPushButton::clicked, this, &MainWindow::sendSelectedCommand);
    connect(stopCmdButton_, &QPushButton::clicked, this, &MainWindow::stopRadar);
    connect(continueCmdButton_, &QPushButton::clicked, this, &MainWindow::continueRadar);
    connect(loadDataButton_, &QPushButton::clicked, this, &MainWindow::loadDataFile);
    connect(processDataButton_, &QPushButton::clicked, this, &MainWindow::processLoadedData);
    connect(&serialManager_, &SerialManager::dataReceived, this, &MainWindow::onSerialDataReceived);
    connect(&serialManager_, &SerialManager::serialError, this, &MainWindow::onSerialError);
    connect(&serialManager_, &SerialManager::stateChanged, this, [this](bool opened) {
        connectButton_->setEnabled(!opened);
        disconnectButton_->setEnabled(opened);
    });

    connect(&rateTimer_, &QTimer::timeout, this, &MainWindow::updateRates);
    rateTimer_.start(1000);
    connect(&serialTickTimer_, &QTimer::timeout, this, &MainWindow::processSerialTick);
    serialTickTimer_.start(100);

    parseWorker_ = new ParseWorker();
    parseWorker_->moveToThread(&parseThread_);

    connect(&parseThread_, &QThread::finished, parseWorker_, &QObject::deleteLater);

    connect(this, &MainWindow::rawDataArrived, parseWorker_, &ParseWorker::enqueueData, Qt::QueuedConnection);
    connect(parseWorker_, &ParseWorker::frameParsed, this, &MainWindow::onFrameParsed, Qt::QueuedConnection);
    connect(parseWorker_, &ParseWorker::parserSpeedUpdated, this, &MainWindow::onParserSpeedUpdated, Qt::QueuedConnection);

    parseThread_.start();

    tcpPointCloudServer_ = new TcpPointCloudServer();
    tcpPointCloudServer_->moveToThread(&tcpThread_);
    connect(&tcpThread_, &QThread::finished, tcpPointCloudServer_, &QObject::deleteLater);
    connect(this, &MainWindow::startTcpServer, tcpPointCloudServer_, &TcpPointCloudServer::startListening, Qt::QueuedConnection);
    connect(tcpPointCloudServer_, &TcpPointCloudServer::logMessage, this, &MainWindow::logMessage, Qt::QueuedConnection);
    connect(tcpPointCloudServer_, &TcpPointCloudServer::statusChanged, this, &MainWindow::onTcpStatusChanged, Qt::QueuedConnection);
    connect(tcpPointCloudServer_, &TcpPointCloudServer::frameSent, this, &MainWindow::onTcpFrameSent, Qt::QueuedConnection);
    tcpThread_.start();

    const int ideal = QThread::idealThreadCount();
    const int processWorkerCount = qBound(1, ideal - 2, 6);
    for (int i = 0; i < processWorkerCount; ++i) {
        auto *thread = new QThread(this);
        auto *worker = new ProcessingWorker();
        worker->moveToThread(thread);
        connect(thread, &QThread::finished, worker, &QObject::deleteLater);
        connect(worker, &ProcessingWorker::frameProcessed, this, &MainWindow::onFrameProcessed, Qt::QueuedConnection);
        connect(worker, &ProcessingWorker::pointCloudReady, tcpPointCloudServer_, &TcpPointCloudServer::broadcastFrame, Qt::QueuedConnection);
        thread->start();
        processThreads_.push_back(thread);
        processingWorkers_.push_back(worker);
    }
    logMessage(QStringLiteral("Processing workers started: %1").arg(processingWorkers_.size()));
    emit startTcpServer(9000);
    updateTcpStatus();

    dataProcessTimer_ = new QTimer(this);
    connect(dataProcessTimer_, &QTimer::timeout, this, &MainWindow::sendNextDataChunk);

    refreshPorts();
    connectButton_->setEnabled(true);
    disconnectButton_->setEnabled(false);
    processDataButton_->setEnabled(false);
}

MainWindow::~MainWindow()
{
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
    resize(900, 650);

    auto *center = new QWidget(this);
    auto *root = new QVBoxLayout(center);

    auto *serialLayout = new QHBoxLayout();
    portCombo_ = new QComboBox(center);
    baudCombo_ = new QComboBox(center);
    baudCombo_->addItems({QStringLiteral("115200"), QStringLiteral("256000"), QStringLiteral("460800"), QStringLiteral("921600")});
    baudCombo_->setCurrentText(QStringLiteral("115200"));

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
    loadCmdButton_ = new QPushButton(QStringLiteral("Load Commands(.txt)"), center);
    sendCmdButton_ = new QPushButton(QStringLiteral("Send Selected"), center);
    stopCmdButton_ = new QPushButton(QStringLiteral("Stop Radar"), center);
    continueCmdButton_ = new QPushButton(QStringLiteral("Continue Radar"), center);
    loadDataButton_ = new QPushButton(QStringLiteral("Load Data(.dat)"), center);
    processDataButton_ = new QPushButton(QStringLiteral("Process Data"), center);
    commandList_ = new QListWidget(center);
    cmdLayout->addWidget(loadCmdButton_);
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
    tcpStatusLabel_ = new QLabel(QStringLiteral("TCP: starting..."), center);
    currentFrameLabel_ = new QLabel(QStringLiteral("Current Frame: -"), center);
    rateLayout->addWidget(rxRateLabel_);
    rateLayout->addWidget(processRateLabel_);
    rateLayout->addWidget(pointsLabel_);
    rateLayout->addWidget(tcpStatusLabel_);
    rateLayout->addWidget(currentFrameLabel_);
    root->addLayout(rateLayout);

    auto *vizLayout = new QHBoxLayout();
    rdMapLabel_ = new QLabel(center);
    rdMapLabel_->setMinimumSize(384, 384);
    rdMapLabel_->setAlignment(Qt::AlignCenter);
    rdMapLabel_->setStyleSheet(QStringLiteral("background:#fff; color:#bbb; border:1px solid #cac9c9;"));
    rdMapLabel_->setText(QStringLiteral("RD Map"));
    vizLayout->addWidget(rdMapLabel_);

    xyCloudLabel_ = new QLabel(center);
    xyCloudLabel_->setMinimumSize(384, 384);
    xyCloudLabel_->setAlignment(Qt::AlignCenter);
    xyCloudLabel_->setStyleSheet(QStringLiteral("background:#fff; color:#bbb; border:1px solid #cac9c9;"));
    xyCloudLabel_->setText(QStringLiteral("2D XY Point Cloud"));
    vizLayout->addWidget(xyCloudLabel_);
    root->addLayout(vizLayout);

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
    if (!serialManager_.open(portCombo_->currentText(), baudCombo_->currentText().toInt(), &err)) {
        QMessageBox::critical(this, QStringLiteral("Open Failed"), err);
        return;
    }

    logMessage(QStringLiteral("Serial opened: %1 @ %2")
                   .arg(portCombo_->currentText())
                   .arg(baudCombo_->currentText()));
}

void MainWindow::onDisconnectClicked()
{
    serialManager_.close();
    logMessage(QStringLiteral("Serial closed."));
}

void MainWindow::loadCommandsFromFile()
{
    const QString filePath = QFileDialog::getOpenFileName(this, QStringLiteral("Open Command File"), QString(), QStringLiteral("Text File (*.txt)"));
    if (filePath.isEmpty()) {
        return;
    }

    QFile file(filePath);
    if (!file.open(QIODevice::ReadOnly | QIODevice::Text)) {
        QMessageBox::critical(this, QStringLiteral("Open File Failed"), file.errorString());
        return;
    }

    commandList_->clear();
    sendQueue_.clear();
    int hexCount = 0;
    int textCount = 0;
    while (!file.atEnd()) {
        QString line = QString::fromUtf8(file.readLine()).trimmed();
        if (line.isEmpty() || line.startsWith('#')) {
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

        auto *item = new QListWidgetItem(line);
        item->setData(Qt::UserRole, raw);
        commandList_->addItem(item);
        sendQueue_.enqueue(raw);
    }

    logMessage(QStringLiteral("[Serial] 命令加载完成，队列长度: %1, hex: %2, text: %3")
                   .arg(sendQueue_.size())
                   .arg(hexCount)
                   .arg(textCount));
}

void MainWindow::sendSelectedCommand()
{
    if (!serialManager_.isOpen()) {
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
    if (!serialManager_.sendBytes(bytes, &err)) {
        QMessageBox::critical(this, QStringLiteral("Send Failed"), err);
        return;
    }
    logMessage(QStringLiteral("[Serial] 发送数据: %1 bytes").arg(bytes.size()));
}
void MainWindow::stopRadar()
{
    if (!serialManager_.isOpen()) {
        QMessageBox::warning(this, QStringLiteral("Serial Not Open"), QStringLiteral("Please connect serial first."));
        return;
    }

   const QByteArray stopCmd = QByteArray::fromHex("FD FC FB FA 04 00 FF 00 02 00 04 03 02 01");
    QString err;
    if (!serialManager_.sendBytes(stopCmd, &err)) {
        QMessageBox::critical(this, QStringLiteral("Send Failed"), err);
        return;
    }
    logMessage(QStringLiteral("[Serial] 发送停止命令"));
}
void MainWindow::continueRadar()
{
    if (!serialManager_.isOpen()) {
        QMessageBox::warning(this, QStringLiteral("Serial Not Open"), QStringLiteral("Please connect serial first."));
        return;
    }

   const QByteArray continueCmd = QByteArray::fromHex("FD FC FB FA 02 00 FE 00 04 03 02 01");
    QString err;
    if (!serialManager_.sendBytes(continueCmd, &err)) {
        QMessageBox::critical(this, QStringLiteral("Send Failed"), err);
        return;
    }
    logMessage(QStringLiteral("[Serial] 发送继续命令"));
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
    if (serialManager_.isOpen()) {
        serialManager_.close();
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
        // 开始处理
        dataSendPos_ = 0;
        logMessage(QStringLiteral("Starting controlled data processing..."));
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

    emit rawDataArrived(chunk);
}
void MainWindow::onSerialDataReceived(const QByteArray &data)
{
    rxBytesThisSecond_ += data.size();
    emit rawDataArrived(data);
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
    pointsLabel_->setText(QStringLiteral("Last Frame Points: %1").arg(lastFramePointCount_));

    rxBytesThisSecond_ = 0;
    framesThisSecond_ = 0;
}

void MainWindow::processSerialTick()
{
    if (!serialManager_.isOpen()) {
        return;
    }

    if (!sendQueue_.isEmpty()) {
        const QByteArray data = sendQueue_.dequeue();
        QString err;
        if (!serialManager_.sendBytes(data, &err)) {
            logMessage(QStringLiteral("Send failed: %1").arg(err));
            return;
        }
    }
}

void MainWindow::logMessage(const QString &message)
{
    const QString ts = QDateTime::currentDateTime().toString(QStringLiteral("HH:mm:ss"));
    logText_->append(QStringLiteral("[%1] %2").arg(ts, message));
}

void MainWindow::onFrameProcessed(int pointCount, const QImage &rdImage, const QImage &xyCloudImage)
{
    ++framesThisSecond_;
    lastFramePointCount_ = pointCount;
    if (!rdImage.isNull()) {
        rdMapLabel_->setPixmap(QPixmap::fromImage(rdImage).scaled(
            rdMapLabel_->size(), Qt::KeepAspectRatio, Qt::FastTransformation));
    }
    if (!xyCloudImage.isNull()) {
        xyCloudLabel_->setPixmap(QPixmap::fromImage(xyCloudImage).scaled(
            xyCloudLabel_->size(), Qt::KeepAspectRatio, Qt::FastTransformation));
    }
}

void MainWindow::onFrameParsed(const RadarFrame &frame)
{
    if (processingWorkers_.isEmpty()) {
        return;
    }
    ProcessingWorker *worker = processingWorkers_[nextProcessWorkerIndex_];
    nextProcessWorkerIndex_ = (nextProcessWorkerIndex_ + 1) % processingWorkers_.size();
    QMetaObject::invokeMethod(worker, "enqueueFrame", Qt::QueuedConnection, Q_ARG(RadarFrame, frame));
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
    lastSentFrameSequence_ = sequence;
    currentFrameLabel_->setText(QStringLiteral("Current Frame: %1").arg(lastSentFrameSequence_));
}

void MainWindow::updateTcpStatus()
{
    if (tcpListening_) {
        tcpStatusLabel_->setText(QStringLiteral("TCP: 0.0.0.0:%1, clients=%2")
                                     .arg(tcpPort_)
                                     .arg(tcpClientCount_));
        return;
    }

    tcpStatusLabel_->setText(QStringLiteral("TCP: stopped (%1)").arg(tcpLastError_));
}
