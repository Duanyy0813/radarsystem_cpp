#pragma once

#include <QByteArray>
#include <QDateTime>
#include <QObject>
#include <QSerialPort>
#include <QThread>
#include <QTimer>
#include <QVector>
#include <atomic>

#include "DataArrival.h"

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
    // 与 close() 等价，但不阻塞调用方：UI 线程点「断开」时用这个，
    // closeImpl() 排到串口线程队列里执行，stateChanged(false) 会回来更新界面。
    void closeAsync();
    bool isOpen() const;
    bool sendLine(const QString &line, QString *errorMessage = nullptr);
    bool sendBytes(const QByteArray &data, QString *errorMessage = nullptr);
    // 丢弃接收缓存中的残留字节（重新下发命令前用，避免旧数据被当成 ACK）。
    // 作为槽经信号连接时可安全排队投递到串口线程，顺序先于后续写命令。
    void clearInputBuffer();

    // 低延迟模式：每读到一批立刻发出，不做聚合。命令配置阶段用，因为
    // 43 条命令是 ACK 锁步的，8 ms 的聚合延迟会乘以条数变成几百毫秒。
    // 推流阶段关掉（默认），改成按批聚合以压低跨线程事件密度。
    void setLowLatency(bool on);

signals:
    // marks: 这批字节里每个子批的到达时刻（见 DataArrival.h）。聚合会把多次
    // readyRead 合成一批发出去，所以必须把这些子批边界一起带上，否则上层只能
    // 拿到「整批发出的时刻」，帧时间戳会跟着聚合窗口一起抖动。
    void dataReceived(const QByteArray &data, const QVector<ArrivalMark> &marks);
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
    void flushPending();
    void setLowLatencyImpl(bool on);

    QSerialPort *serial_;
    std::atomic_bool opened_{false};

    // ---- 读取聚合 ----
    // 雷达推流 8~10 MB/s 时 QSerialPort 每秒能触发上千次 readyRead。每一次
    // 都是一次跨线程投递（主线程做统计转发、解析线程做解析），事件队列会被
    // 打成上百个几千字节的小事件，主线程光是在队列里排队就够卡了。
    // 所以驱动缓冲仍在 readyRead 里立刻读空（不会溢出），但读到的字节先攒在
    // 这里，满 kFlushBytes 或过了 kFlushIntervalMs 再作为一批发出去。
    // 聚合只影响"多久发一次"，不改变字节顺序与内容。
    QByteArray pendingRead_;
    // 与 pendingRead_ 一一对应的子批到达标记：endOffset 以 pendingRead_ 的长度
    // 为基准（见 flushPending 的说明）。
    QVector<ArrivalMark> pendingMarks_;
    bool lowLatency_ = false;
    // 必须是 this 的子对象指针：成员 QObject 不会随 moveToThread 一起迁移，
    // 在串口线程里 start() 一个属于主线程的定时器会直接失效。
    QTimer *flushTimer_ = nullptr;
    static constexpr int kFlushIntervalMs = 8;   // 约 125 批/秒
    static constexpr int kFlushBytes = 64 * 1024; // 大包直接发，不等定时器
};
