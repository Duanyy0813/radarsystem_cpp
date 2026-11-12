#include "ParseWorker.h"

#include <QDateTime>

ParseWorker::ParseWorker(QObject *parent)
    : QObject(parent)
{
}

void ParseWorker::enqueueData(const QByteArray &data, const QVector<ArrivalMark> &marks)
{
    if (data.isEmpty()) {
        return;
    }

    bool needSchedule = false;
    {
        QMutexLocker locker(&mutex_);
        PendingChunk chunk;
        chunk.bytes = data;
        chunk.marks = marks;
        // 没带标记（回放文件、测试程序）时按「现在」补一条：调用方交进来的
        // 这一刻就是这批字节能对应的到达时刻。
        if (chunk.marks.isEmpty()) {
            chunk.marks.append(ArrivalMark{data.size(), QDateTime::currentMSecsSinceEpoch()});
        }
        byteQueue_.enqueue(chunk);
        if (!processScheduled_) {
            processScheduled_ = true;
            needSchedule = true;
        }
    }

    if (needSchedule) {
        QMetaObject::invokeMethod(this, "processPending", Qt::QueuedConnection);
    }
}

void ParseWorker::resetParser()
{
    {
        QMutexLocker locker(&mutex_);
        byteQueue_.clear();
        processScheduled_ = false;
    }
    parser_.reset();
    emit parserDiagnostics(parser_.takeDiagnostics());
    emit parserStatsUpdated(parser_.statsText());
}

void ParseWorker::processPending()
{
    QByteArray merged;
    QVector<ArrivalMark> mergedMarks;
    {
        QMutexLocker locker(&mutex_);
        while (!byteQueue_.isEmpty()) {
            const PendingChunk chunk = byteQueue_.dequeue();
            const qint64 base = merged.size();
            for (ArrivalMark mark : chunk.marks) {
                // 子批标记的相对偏移 -> 合并缓冲里的绝对偏移
                mark.endOffset += base;
                mergedMarks.append(mark);
            }
            merged.append(chunk.bytes);
        }
        processScheduled_ = false;
    }

    if (merged.isEmpty()) {
        return;
    }

    // 解析器按「帧尾字节落在哪个子批」查出该批的到达时刻，作为帧时间戳；
    // 这样一次 consume 里即便连着出好几帧，每帧也各有自己真实的接收时刻，
    // 不会共用同一个「解析完的时刻」。
    const QVector<RadarFrame> frames = parser_.consume(merged, mergedMarks);
    for (const RadarFrame &frame : frames) {
        emit frameParsed(frame);
    }
    emit parserSpeedUpdated(parser_.parseSpeedFps());

    const QString diagnostics = parser_.takeDiagnostics();
    if (!diagnostics.isEmpty()) {
        emit parserDiagnostics(diagnostics);
    }

    // 每 5 秒打一次运行统计，让「没有点云」时能直接看出卡在哪一步：
    // 包数不涨=链路/波特率问题，帧弃涨=丢包或数据不完整凑不齐固定帧长。
    if (!statsTimer_.isValid()) {
        statsTimer_.start();
    }
    if (statsTimer_.elapsed() >= 5000) {
        statsTimer_.restart();
        emit parserStatsUpdated(parser_.statsText());
    }
}
