#pragma once

#include <QObject>
#include <QSerialPort>
#include <QThread>
#include <atomic>

// 雷达推流速率极高（USB CDC 下可达 10+ MB/s），QSerialPort 的 readyRead
// 必须在驱动缓冲溢出前被及时处理。若串口对象运行在主线程，主线程只要
// 被 3D 渲染 / 图像编码等阻塞几毫秒，驱动缓冲就会溢出丢字节，表现为
// ICLT 尾错风暴、帧永远凑不齐 3072 chirps、完全无点云输出。
//
// 因此本对象必须 moveToThread 到专用线程使用（见 MainWindow）：
//   serialManager_ = new SerialManager();
//   serialManager_->moveToThread(serialThread_);
//   serialThread_->start();
//
// 公开方法可从任意线程调用：在串口线程之外调用时会自动投递到串口
// 线程执行，同步方法（open/close/send*）阻塞等待结果，语义与单线程
// 版本一致；isOpen() 读原子标志，随时可调。
class SerialManager : public QObject
{
    Q_OBJECT

public:
    explicit SerialManager(QObject *parent = nullptr);
    ~SerialManager() override;

    bool open(const QString &portName, qint32 baudRate, QString *errorMessage = nullptr);
    void close();
    bool isOpen() const;
    bool sendLine(const QString &line, QString *errorMessage = nullptr);
    bool sendBytes(const QByteArray &data, QString *errorMessage = nullptr);
    // 丢弃接收缓存中的残留字节（重新下发命令前用，避免旧数据被当成 ACK）。
    // 作为槽经信号连接时可安全排队投递到串口线程，顺序先于后续写命令。
    void clearInputBuffer();

signals:
    void dataReceived(const QByteArray &data);
    void serialError(const QString &errorText);
    void stateChanged(bool opened);

private slots:
    void onReadyRead();
    void onErrorOccurred(QSerialPort::SerialPortError error);

private:
    // 以下实现只在串口线程内执行
    bool openImpl(const QString &portName, qint32 baudRate, QString *errorMessage);
    void closeImpl();
    bool sendImpl(const QByteArray &bytes, QString *errorMessage);
    void clearInputImpl();

    QSerialPort *serial_;
    std::atomic_bool opened_{false};
};
