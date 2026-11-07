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
}
