#include "ParseWorker.h"

#include <QTimer>

ParseWorker::ParseWorker(QObject *parent)
    : QObject(parent)
{
    auto *timer = new QTimer(this);
    connect(timer, &QTimer::timeout, this, &ParseWorker::processPending);
    timer->start(2);
}

void ParseWorker::enqueueData(const QByteArray &data)
{
    if (data.isEmpty()) {
        return;
    }
    QMutexLocker locker(&mutex_);
    byteQueue_.enqueue(data);
}

void ParseWorker::processPending()
{
    QByteArray merged;
    {
        QMutexLocker locker(&mutex_);
        while (!byteQueue_.isEmpty()) {
            merged.append(byteQueue_.dequeue());
        }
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
