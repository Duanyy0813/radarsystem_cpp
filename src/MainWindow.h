#pragma once

#include <QMainWindow>
#include <QString>
#include <QQueue>
#include <QThread>
#include <QTimer>
#include <QVector>

#include "RadarParser.h"
#include "SerialManager.h"
#include "TcpPointCloudServer.h"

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
    void sendSelectedCommand();
    void stopRadar();
    void continueRadar();
    void loadDataFile();
    void processLoadedData();
    void sendNextDataChunk();
    void onSerialDataReceived(const QByteArray &data);
    void onSerialError(const QString &errorText);
    void updateRates();
    void processSerialTick();
    void onFrameProcessed(int pointCount, const QImage &rdImage, const QImage &xyCloudImage);
    void onFrameParsed(const RadarFrame &frame);
    void onParserSpeedUpdated(double fps);
    void onTcpStatusChanged(bool listening, quint16 port, int clientCount, const QString &lastError);
    void onTcpFrameSent(qint64 sequence);
    void updateTcpStatus();

signals:
    void rawDataArrived(const QByteArray &data);
    void startTcpServer(quint16 port);

private:
    void buildUi();
    void logMessage(const QString &message);

    SerialManager serialManager_;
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
    QLabel *rdMapLabel_ = nullptr;
    QLabel *xyCloudLabel_ = nullptr;

    QTimer rateTimer_;
    qint64 rxBytesThisSecond_ = 0;
    int framesThisSecond_ = 0;
    int lastFramePointCount_ = 0;
    double parserFps_ = 0.0;
    bool tcpListening_ = false;
    quint16 tcpPort_ = 0;
    int tcpClientCount_ = 0;
    QString tcpLastError_;
    qint64 lastSentFrameSequence_ = 0;
    QQueue<QByteArray> sendQueue_;
    QTimer serialTickTimer_;
    QTimer *dataProcessTimer_ = nullptr;
    QByteArray loadedData_;
    int dataSendPos_ = 0;
};
