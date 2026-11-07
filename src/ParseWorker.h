#pragma once

#include <QObject>
#include <QMutex>
#include <QQueue>

#include "RadarParser.h"

class QTimer;

class ParseWorker : public QObject
{
    Q_OBJECT

public:
    explicit ParseWorker(QObject *parent = nullptr);

public slots:
    void enqueueData(const QByteArray &data);
    void processPending();

signals:
    void frameParsed(const RadarFrame &frame);
    void parserSpeedUpdated(double fps);

private:
    QMutex mutex_;
    QQueue<QByteArray> byteQueue_;
    RadarParser parser_;
    bool processScheduled_ = false;
};
