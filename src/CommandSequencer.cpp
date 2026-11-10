#include "CommandSequencer.h"

#include <QTimer>
#include <QtGlobal>

namespace
{
const QByteArray kHeader = QByteArray::fromHex("FDFCFBFA");
const QByteArray kTrailer = QByteArray::fromHex("04030201");
constexpr int kHeaderLen = 4;
constexpr int kLenFieldLen = 2;
constexpr int kTrailerLen = 4;
constexpr int kMaxBodyLen = 4096;
constexpr int kRxBufferCap = 64 * 1024;

quint8 byteAt(const QByteArray &data, int index)
{
    return static_cast<quint8>(data.at(index));
}

// 从缓冲区头部切出一个完整帧；帧不完整时返回 false 并保留数据等待后续字节。
bool extractFrame(QByteArray &buffer, QByteArray *frame)
{
    for (;;) {
        const int headerPos = buffer.indexOf(kHeader);
        if (headerPos < 0) {
            // 没有帧头，只保留可能是半个帧头的尾巴
            if (buffer.size() > kHeaderLen - 1) {
                buffer = buffer.right(kHeaderLen - 1);
            }
            return false;
        }
        if (headerPos > 0) {
            buffer.remove(0, headerPos);
        }
        if (buffer.size() < kHeaderLen + kLenFieldLen) {
            return false;
        }

        const int bodyLen = byteAt(buffer, 4) | (byteAt(buffer, 5) << 8);
        if (bodyLen < 3 || bodyLen > kMaxBodyLen) {
            buffer.remove(0, 1); // 长度不合理，丢掉一个字节重新同步
            continue;
        }

        const int total = kHeaderLen + kLenFieldLen + bodyLen + kTrailerLen;
        if (buffer.size() < total) {
            return false;
        }
        if (buffer.mid(kHeaderLen + kLenFieldLen + bodyLen, kTrailerLen) != kTrailer) {
            buffer.remove(0, 1); // 尾标不匹配，继续找下一个帧头
            continue;
        }

        *frame = buffer.left(total);
        buffer.remove(0, total);
        return true;
    }
}
} // namespace

CommandSequencer::CommandSequencer(QObject *parent)
    : QObject(parent)
    , ackTimer_(new QTimer(this))
    , gapTimer_(new QTimer(this))
{
    ackTimer_->setSingleShot(true);
    gapTimer_->setSingleShot(true);
    connect(ackTimer_, &QTimer::timeout, this, &CommandSequencer::onAckTimeout);
    connect(gapTimer_, &QTimer::timeout, this, &CommandSequencer::sendCurrent);
}

void CommandSequencer::setInterCommandDelayMs(int ms)
{
    interCommandDelayMs_ = qMax(0, ms);
}

void CommandSequencer::setTimeoutMs(int ms)
{
    timeoutMs_ = qMax(10, ms);
}

void CommandSequencer::setMaxRetries(int retries)
{
    maxRetries_ = qMax(0, retries);
}

void CommandSequencer::setRetryOnStatusError(bool retry)
{
    retryOnStatusError_ = retry;
}

void CommandSequencer::setRetryDelayMs(int ms)
{
    retryDelayMs_ = qMax(0, ms);
}

void CommandSequencer::start(const QVector<Item> &items)
{
    if (items.isEmpty()) {
        emit logLine(QStringLiteral("命令列表为空，未开始下发"));
        return;
    }
    abort();

    items_ = items;
    index_ = -1;
    retries_ = 0;
    sentCount_ = 0;
    failedCount_ = 0;
    statusErrorCount_ = 0;
    timeoutCount_ = 0;
    failedLabels_.clear();
    rxBuffer_.clear();
    running_ = true;

    emit logLine(QStringLiteral("开始下发配置序列，共 %1 条（等待 ACK，超时 %2 ms，最多重试 %3 次）")
                     .arg(items_.size())
                     .arg(timeoutMs_)
                     .arg(maxRetries_));
    // 雷达可能还在推流，先清掉接收缓存里的历史数据，否则第一条命令等不到 ACK
    emit drainRequested();
    next();
}

void CommandSequencer::abort()
{
    if (!running_ && !waitingAck_) {
        return;
    }
    ackTimer_->stop();
    gapTimer_->stop();
    running_ = false;
    waitingAck_ = false;
    rxBuffer_.clear();
}

void CommandSequencer::next()
{
    ++index_;
    if (index_ >= items_.size()) {
        running_ = false;
        emit logLine(QStringLiteral("配置序列结束：成功 %1 条，失败 %2 条（错误码 %3 条，无响应 %4 条）")
                         .arg(sentCount_)
                         .arg(failedCount_)
                         .arg(statusErrorCount_)
                         .arg(timeoutCount_));
        if (failedCount_ > 0) {
            emit logLine(QStringLiteral("仍然失败的命令（雷达没有接受，以下寄存器不会生效）："));
            for (const QString &label : failedLabels_) {
                emit logLine(QStringLiteral("    - %1").arg(label));
            }
            emit logLine(QStringLiteral("注意：失败项表示雷达没有接受该寄存器配置，"
                                        "数据流可能仍会启动，但 chirp/通道参数可能与预期不一致"));
        }
        emit sequenceFinished(sentCount_, failedCount_);
        return;
    }
    if (interCommandDelayMs_ > 0 || items_.at(index_).preDelayMs > 0) {
        // per-item preDelayMs 优先于全局节奏：官方流程只有校准寄存器写完后
        // 需要 ~125ms 生效时间，其余命令 0-1ms 连发，不能一刀切全慢下来
        gapTimer_->start(qMax(interCommandDelayMs_, items_.at(index_).preDelayMs));
    } else {
        sendCurrent();
    }
}

void CommandSequencer::sendCurrent()
{
    if (!running_ || index_ < 0 || index_ >= items_.size()) {
        return;
    }

    const Item &item = items_.at(index_);
    emit itemStarted(index_, item.label);

    // 一问一答协议里没有序号，能保证「答」对应本条「问」的唯一办法是：
    // 问之前先把上一条的残留答清干净。
    // 命令文件里 0x0001（寄存器块写）出现十几次，一旦上一条的迟到 ACK 被
    // 当成本条的结果，之后每条都会错位一格，而且界面全部显示 [OK]，
    // 雷达实际拿到的却是错位后的配置（chirp/通道参数不对 -> 解析结果不对）。
    rxBuffer_.clear();
    if (item.expectAck) {
        emit drainRequested();
    }

    emit writeRequested(item.bytes);

    if (!item.expectAck) {
        // 纯文本行等非命令帧，没有 ACK 概念，发完即过
        ++sentCount_;
        emit itemFinished(index_, true, 0, retries_);
        next();
        return;
    }

    pendingCmdLabel_ = item.label;
    pendingPayload_.clear();
    pendingCmdId_ = 0;
    if (item.bytes.size() >= 8) {
        pendingCmdId_ = static_cast<quint8>(byteAt(item.bytes, 6))
                        | (static_cast<quint8>(byteAt(item.bytes, 7)) << 8);
    }
    waitingAck_ = true;
    ackTimer_->start(timeoutMs_);
}

void CommandSequencer::onBytesReceived(const QByteArray &data)
{
    if (!running_) {
        return;
    }

    rxBuffer_.append(data);
    if (rxBuffer_.size() > kRxBufferCap) {
        // 推流期间缓存可能暴涨，只保留尾部，避免内存无界
        rxBuffer_ = rxBuffer_.right(kRxBufferCap / 2);
    }

    QByteArray frame;
    while (extractFrame(rxBuffer_, &frame)) {
        handleFrame(frame);
    }
}

void CommandSequencer::handleFrame(const QByteArray &frame)
{
    quint16 cmdId = 0;
    int status = 0;
    if (!parseResponse(frame, &cmdId, &status)) {
        return; // 不是响应帧（例如雷达数据帧），忽略
    }
    if (!waitingAck_) {
        return; // 迟到的 ACK 或清缓存前残留的响应
    }
    if (cmdId != (pendingCmdId_ & 0x00FF)) {
        emit logLine(QStringLiteral("收到 cmd=0x%1 的响应，与当前等待的 %2 不匹配，继续等待")
                         .arg(cmdId, 2, 16, QLatin1Char('0'))
                         .arg(pendingCmdLabel_));
        return;
    }

    // 拆出响应负载（body 去掉 cmd/标志/status 三个字节），供读命令展示内容
    const int bodyLen = byteAt(frame, 4) | (byteAt(frame, 5) << 8);
    const int bodyStart = kHeaderLen + kLenFieldLen;
    const int payloadStart = bodyStart + 3;
    if (bodyLen > 3 && frame.size() >= bodyStart + bodyLen) {
        pendingPayload_ = frame.mid(payloadStart, bodyLen - 3);
    } else {
        pendingPayload_.clear();
    }

    finishCurrent(status == 0, status);
}

bool CommandSequencer::parseResponse(const QByteArray &frame, quint16 *cmdId, int *status)
{
    if (frame.size() < kHeaderLen + kLenFieldLen + 3 + kTrailerLen) {
        return false;
    }
    if (!frame.startsWith(kHeader)) {
        return false;
    }
    const int bodyLen = byteAt(frame, 4) | (byteAt(frame, 5) << 8);
    if (bodyLen < 3 || frame.size() < kHeaderLen + kLenFieldLen + bodyLen) {
        return false;
    }

    const int bodyStart = kHeaderLen + kLenFieldLen;
    const quint8 cmdLow = byteAt(frame, bodyStart);
    const quint8 cmdHigh = byteAt(frame, bodyStart + 1);
    // 响应帧在命令字的高字节上打 0x01 标志；请求帧该位为 0
    if ((cmdHigh & 0x01) == 0) {
        return false;
    }
    if (cmdId) {
        *cmdId = cmdLow;
    }
    if (status) {
        *status = byteAt(frame, bodyStart + 2);
    }
    return true;
}

void CommandSequencer::finishCurrent(bool ok, int status)
{
    ackTimer_->stop();
    waitingAck_ = false;

    // 雷达返回非 0 错误码（例如 SetRxChannelBit 的 0001）说明这条寄存器没写进去。
    // 寄存器没写进去，数据流照样会启动，但 chirp/通道/波形参数是旧的 —— 表现为
    // “雷达启动了，但解析出来的结果不对”。所以这里一律重试，而不是只记一条日志。
    // 0x00FF / 0x00FE（进/出命令模式）尤其关键：它们失败后续写入全部白做。
    if (!ok && running_ && status > 0 && retryOnStatusError_ && retries_ < maxRetries_) {
        ++retries_;
        const bool critical = (pendingCmdId_ == 0x00FF) || (pendingCmdId_ == 0x00FE);
        emit logLine(QStringLiteral("%1 返回错误码 0x%2%3，%4 ms 后第 %5 次重发")
                         .arg(pendingCmdLabel_)
                         .arg(status, 2, 16, QLatin1Char('0'))
                         .arg(critical ? QStringLiteral("（命令模式切换失败）") : QString())
                         .arg(retryDelayMs_)
                         .arg(retries_));
        scheduleResend();
        return;
    }

    if (ok) {
        ++sentCount_;
        if (!pendingPayload_.isEmpty()) {
            emit readResponse(index_, pendingPayload_);
        }
    } else {
        ++failedCount_;
        if (status >= 0) {
            ++statusErrorCount_;
        } else {
            ++timeoutCount_;
        }
        failedLabels_.append(pendingCmdLabel_);
    }
    emit itemFinished(index_, ok, status, retries_);
    if (!ok) {
        emit logLine(QStringLiteral("%1 最终失败：%2（已重试 %3 次）")
                         .arg(pendingCmdLabel_)
                         .arg(status >= 0 ? QStringLiteral("错误码 0x%1").arg(status, 2, 16, QLatin1Char('0'))
                                          : QStringLiteral("无响应"))
                         .arg(retries_));
    }
    pendingCmdLabel_.clear();
    pendingPayload_.clear();
    retries_ = 0;
    next();
}

void CommandSequencer::onAckTimeout()
{
    if (!waitingAck_ || !running_) {
        return;
    }
    waitingAck_ = false;

    if (retries_ >= maxRetries_) {
        emit logLine(QStringLiteral("%1 等待 ACK 超时，已达最大重试次数 %2，跳过")
                         .arg(pendingCmdLabel_)
                         .arg(maxRetries_));
        failedLabels_.append(pendingCmdLabel_);
        pendingCmdLabel_.clear();
        retries_ = 0;
        ++failedCount_;
        ++timeoutCount_;
        emit itemFinished(index_, false, -1, maxRetries_);
        next();
        return;
    }

    ++retries_;
    emit logLine(QStringLiteral("%1 等待 ACK 超时（%2 ms），第 %3 次重发，先清空接收缓存")
                     .arg(pendingCmdLabel_)
                     .arg(timeoutMs_)
                     .arg(retries_));
    scheduleResend();
}

void CommandSequencer::scheduleResend()
{
    // 等一小会儿再发：雷达刚回完错误码/正忙时立刻重问，大概率拿到同样的错误码
    if (retryDelayMs_ > 0) {
        QTimer::singleShot(retryDelayMs_, this, &CommandSequencer::resendCurrent);
    } else {
        resendCurrent();
    }
}

void CommandSequencer::resendCurrent()
{
    if (!running_ || index_ < 0 || index_ >= items_.size()) {
        return;
    }
    waitingAck_ = false;
    rxBuffer_.clear();
    emit drainRequested();
    emit writeRequested(items_.at(index_).bytes);
    waitingAck_ = true;
    ackTimer_->start(timeoutMs_);
}
