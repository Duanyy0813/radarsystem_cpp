#pragma once

#include <QByteArray>
#include <QObject>
#include <QString>
#include <QVector>

class QTimer;

// 按「发一条 → 等一条 ACK → 再发下一条」的锁步方式下发雷达命令。
//
// 协议帧（参考上位机抓包）：
//   FD FC FB FA | len(2, LE) | body(len) | 04 03 02 01
//   body = cmdId(2, LE) | 载荷...
//   ACK  body = cmdIdLow | 0x01 | status(1) | ...
//        status == 0 成功；非 0 为雷达返回的错误码（例如 0001）。
//
// 设计要点：
//   * 不直接持有串口，只发 writeRequested / drainRequested 信号，便于单独测试；
//   * 超时未收到 ACK 时先清空接收缓存再重发，最多重试 maxRetries 次；
//   * 雷达持续推流时缓存里会混入大量数据帧，解析器按帧头和尾标严格校验，
//     校验不过就丢弃一个字节重新同步，不会卡死。
class CommandSequencer : public QObject
{
    Q_OBJECT

public:
    struct Item
    {
        QByteArray bytes;           // 完整命令帧（或纯文本行）
        QString label;              // 日志用描述
        bool expectAck = false;     // 是否是雷达命令帧（需要等 ACK）
        // 发送本条前额外等待的毫秒数。官方流程里校准寄存器(0x0001 seg=16)写完后
        // 必须留 ~125ms 让寄存器生效，其余命令 0-1ms 连发，见 commond_official.txt。
        int preDelayMs = 0;
    };

    explicit CommandSequencer(QObject *parent = nullptr);

    // 下发节奏与容错参数
    void setInterCommandDelayMs(int ms);
    void setTimeoutMs(int ms);
    void setMaxRetries(int retries);
    void setRetryOnStatusError(bool retry);
    // 重发前的等待时间。雷达返回错误码时往往还没处理完上一条，立刻重发
    // 大概率还是同一个错误码，留一点间隙成功率明显更高。
    void setRetryDelayMs(int ms);

    void start(const QVector<Item> &items);
    void abort();
    bool isRunning() const { return running_; }

    // 串口收到的原始字节直接丢进来；非命令帧会被忽略
    void onBytesReceived(const QByteArray &data);

    // 解析一帧命令响应，成功返回 true 并填充 status（供单元测试使用）
    static bool parseResponse(const QByteArray &frame, quint16 *cmdId, int *status);

signals:
    void writeRequested(const QByteArray &bytes);
    void drainRequested();
    void itemStarted(int index, const QString &label);
    void itemFinished(int index, bool ok, int status, int retries);
    void sequenceFinished(int sent, int failed);
    void logLine(const QString &text);
    // 读命令(ReadVersion/ReadSerialNumber/ReadModuleName 等)的响应负载。
    // body 去掉 cmd(2)+标志(1)+status(1) 后的剩余字节；无负载的普通 ACK 不发此信号。
    void readResponse(int index, const QByteArray &payload);

private slots:
    void sendCurrent();
    void onAckTimeout();
    void resendCurrent();

private:
    void handleFrame(const QByteArray &frame);
    void finishCurrent(bool ok, int status);
    void next();
    void scheduleResend();

    QVector<Item> items_;
    int index_ = -1;
    int retries_ = 0;
    int sentCount_ = 0;
    int failedCount_ = 0;
    int statusErrorCount_ = 0;   // 雷达明确返回非 0 错误码
    int timeoutCount_ = 0;       // 完全没有响应，超过重试上限后跳过
    bool running_ = false;
    bool waitingAck_ = false;

    int interCommandDelayMs_ = 1;
    int timeoutMs_ = 300;
    int maxRetries_ = 3;
    int retryDelayMs_ = 60;
    bool retryOnStatusError_ = true;

    // 序列结束时逐条列出仍然失败的命令，方便直接定位是哪条寄存器没写进去
    QVector<QString> failedLabels_;

    QByteArray rxBuffer_;
    QString pendingCmdLabel_;
    quint16 pendingCmdId_ = 0;
    QByteArray pendingPayload_;  // 本条命令响应里的读数据（无则空）

    QTimer *ackTimer_ = nullptr;
    QTimer *gapTimer_ = nullptr;
};
