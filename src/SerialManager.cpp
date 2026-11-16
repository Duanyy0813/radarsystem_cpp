#include "SerialManager.h"

SerialManager::SerialManager(QObject *parent)
    : QObject(parent)
    // 作为本对象的子对象一起 moveToThread；必须用指针而非值成员，
    // 否则 QSerialPort 留在创建线程里，readyRead 仍会被 UI 阻塞拖垮。
    , serial_(new QSerialPort(this))
    , flushTimer_(new QTimer(this))
{
    // 信号参数要跨线程排队传递，必须先注册元类型
    qRegisterMetaType<ArrivalMark>("ArrivalMark");
    qRegisterMetaType<QVector<ArrivalMark>>("QVector<ArrivalMark>");

    connect(serial_, &QSerialPort::readyRead, this, &SerialManager::onReadyRead);
    connect(serial_, &QSerialPort::errorOccurred, this, &SerialManager::onErrorOccurred);

    // 单次定时器：一批数据发完后不再自动重启，等下一次 readyRead 再起。
    flushTimer_->setSingleShot(true);
    flushTimer_->setInterval(kFlushIntervalMs);
    connect(flushTimer_, &QTimer::timeout, this, &SerialManager::flushPending);
}

SerialManager::~SerialManager() = default;

bool SerialManager::open(const QString &portName, qint32 baudRate, QString *errorMessage)
{
    if (QThread::currentThread() == thread()) {
        return openImpl(portName, baudRate, errorMessage);
    }
    bool ok = false;
    QString err;
    QMetaObject::invokeMethod(this, [this, &portName, baudRate, &ok, &err]() {
        ok = openImpl(portName, baudRate, &err);
    }, Qt::BlockingQueuedConnection);
    if (errorMessage) {
        *errorMessage = err;
    }
    return ok;
}

void SerialManager::close()
{
    if (QThread::currentThread() == thread()) {
        closeImpl();
        return;
    }
    QMetaObject::invokeMethod(this, [this]() {
        closeImpl();
    }, Qt::BlockingQueuedConnection);
}

void SerialManager::closeAsync()
{
    if (QThread::currentThread() == thread()) {
        closeImpl();
        return;
    }
    // 不阻塞 UI：QSerialPort::close() 在 USB CDC 口上可能等驱动收尾，
    // 不能让「断开」按钮把主线程一起拖住。关完由 stateChanged(false) 更新界面。
    QMetaObject::invokeMethod(this, [this]() {
        closeImpl();
    }, Qt::QueuedConnection);
}

bool SerialManager::isOpen() const
{
    // 原子标志：主线程随时可查，不跨线程调 QSerialPort
    return opened_.load(std::memory_order_acquire);
}

bool SerialManager::sendLine(const QString &line, QString *errorMessage)
{
    QByteArray bytes = line.toUtf8();
    if (!bytes.endsWith('\n')) {
        bytes.append('\n');
    }
    return sendBytes(bytes, errorMessage);
}

bool SerialManager::sendBytes(const QByteArray &data, QString *errorMessage)
{
    if (QThread::currentThread() == thread()) {
        return sendImpl(data, errorMessage);
    }
    bool ok = false;
    QString err;
    QMetaObject::invokeMethod(this, [this, data, &ok, &err]() {
        ok = sendImpl(data, &err);
    }, Qt::BlockingQueuedConnection);
    if (errorMessage) {
        *errorMessage = err;
    }
    return ok;
}

void SerialManager::clearInputBuffer()
{
    if (QThread::currentThread() == thread()) {
        clearInputImpl();
        return;
    }
    QMetaObject::invokeMethod(this, [this]() {
        clearInputImpl();
    }, Qt::BlockingQueuedConnection);
}

// ---- 以下实现只运行在串口线程 ----

bool SerialManager::openImpl(const QString &portName, qint32 baudRate, QString *errorMessage)
{
    if (serial_->isOpen()) {
        serial_->close();
    }

    serial_->setPortName(portName);
    serial_->setBaudRate(baudRate);
    serial_->setDataBits(QSerialPort::Data8);
    serial_->setParity(QSerialPort::NoParity);
    serial_->setStopBits(QSerialPort::OneStop);
    serial_->setFlowControl(QSerialPort::NoFlowControl);

    if (!serial_->open(QIODevice::ReadWrite)) {
        opened_.store(false, std::memory_order_release);
        if (errorMessage) {
            *errorMessage = serial_->errorString();
        }
        return false;
    }

    opened_.store(true, std::memory_order_release);
    emit stateChanged(true);
    return true;
}

void SerialManager::closeImpl()
{
    // 关闭前把没交出去的尾巴丢掉：下次打开时它已经是过期数据
    pendingRead_.clear();
    pendingMarks_.clear();
    flushTimer_->stop();

    if (!serial_->isOpen()) {
        opened_.store(false, std::memory_order_release);
        return;
    }
    serial_->close();
    opened_.store(false, std::memory_order_release);
    emit stateChanged(false);
}

bool SerialManager::sendImpl(const QByteArray &bytes, QString *errorMessage)
{
    if (!serial_->isOpen()) {
        if (errorMessage) {
            *errorMessage = QStringLiteral("Serial port is not open");
        }
        return false;
    }

    const qint64 written = serial_->write(bytes);
    if (written < 0) {
        if (errorMessage) {
            *errorMessage = serial_->errorString();
        }
        return false;
    }
    return true;
}

void SerialManager::clearInputImpl()
{
    // 待发的聚合缓冲也要清：它是"已经读进来但还没交出去"的旧数据，
    // 留着会被当成下一条命令的 ACK。
    pendingRead_.clear();
    pendingMarks_.clear();
    flushTimer_->stop();

    if (!serial_->isOpen()) {
        return;
    }
    // 只清驱动缓冲是不够的：已经读进 Qt 内部缓冲、但 readyRead 还没派发的
    // 旧 ACK 仍会在下一次事件循环里冒出来，被当成当前命令的响应。
    // 所以先把 Qt 缓冲掏空丢弃，再清驱动缓冲，再掏一次。
    serial_->readAll();
    serial_->clear(QSerialPort::Input);
    serial_->readAll();
}

void SerialManager::setLowLatency(bool on)
{
    if (QThread::currentThread() == thread()) {
        setLowLatencyImpl(on);
        return;
    }
    // 排队投递即可：命令下发本身也要经过串口线程，队列顺序天然保证
    // "先切低延迟，后收 ACK"。不阻塞调用方（可能正处在主线程的按钮响应里）。
    QMetaObject::invokeMethod(this, [this, on]() { setLowLatencyImpl(on); },
                              Qt::QueuedConnection);
}

void SerialManager::setLowLatencyImpl(bool on)
{
    if (lowLatency_ == on) {
        return;
    }
    lowLatency_ = on;
    if (on) {
        // 切过去之前攒下的字节立刻发出，不留尾巴
        flushPending();
    }
}

void SerialManager::onReadyRead()
{
    // 立刻读空驱动缓冲（防止 overrun 丢字节），但先攒着不往外发。
    const QByteArray data = serial_->readAll();
    if (data.isEmpty()) {
        return;
    }

    // 这批字节的到达时刻。readyRead 是驱动报告「缓冲区里有数据」时发出的，
    // readAll() 一返回就取墙钟，这是用户态能拿到的最接近「数据被主机接收」
    // 的时刻；再往后拖（等解析、等帧凑齐）只会叠加本进程自己的调度延迟。
    const qint64 arrivedMs = QDateTime::currentMSecsSinceEpoch();

    pendingRead_.append(data);
    pendingMarks_.append(ArrivalMark{pendingRead_.size(), arrivedMs});

    // 命令配置阶段不做聚合：43 条命令是 ACK 锁步的，每条都等 8 ms
    // 会累积成几百毫秒的配置时间。
    if (lowLatency_ || pendingRead_.size() >= kFlushBytes) {
        flushPending();
        return;
    }
    if (!flushTimer_->isActive()) {
        flushTimer_->start();
    }
}

void SerialManager::flushPending()
{
    flushTimer_->stop();
    if (pendingRead_.isEmpty()) {
        pendingMarks_.clear();
        return;
    }
    // swap 而不是拷贝：这批最多 64 KB，直接交出所有权
    QByteArray batch;
    batch.swap(pendingRead_);
    QVector<ArrivalMark> marks;
    marks.swap(pendingMarks_);
    emit dataReceived(batch, marks);
}

void SerialManager::onErrorOccurred(QSerialPort::SerialPortError error)
{
    if (error == QSerialPort::NoError) {
        return;
    }
    emit serialError(serial_->errorString());
}
