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
    // Called when the radar leaves command mode and starts streaming (or when
    // a replay file is loaded): drop buffered command ACKs and the half frame,
    // then re-learn the chirp count for the newly loaded configuration.
    void resetParser();

signals:
    void frameParsed(const RadarFrame &frame);
    void parserSpeedUpdated(double fps);
    void parserDiagnostics(const QString &text);
    void parserStatsUpdated(const QString &text);

private:
    QMutex mutex_;
    QQueue<QByteArray> byteQueue_;
    RadarParser parser_;
    bool processScheduled_ = false;
    QElapsedTimer statsTimer_;
};
