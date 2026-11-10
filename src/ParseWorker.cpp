#include "ParseWorker.h"

ParseWorker::ParseWorker(QObject *parent)
    : QObject(parent)
{
}

void ParseWorker::enqueueData(const QByteArray &data)
{
    if (data.isEmpty()) {
        return;
    }

    bool needSchedule = false;
    {
        QMutexLocker locker(&mutex_);
        byteQueue_.enqueue(data);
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
    {
        QMutexLocker locker(&mutex_);
        while (!byteQueue_.isEmpty()) {
            merged.append(byteQueue_.dequeue());
        }
        processScheduled_ = false;
    }

    if (merged.isEmpty()) {
        return;
    }

    const QVector<RadarFrame> frames = parser_.consume(merged);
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
