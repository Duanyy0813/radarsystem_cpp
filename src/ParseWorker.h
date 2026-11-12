#pragma once

#include <QObject>
#include <QMutex>
#include <QQueue>

#include "DataArrival.h"
#include "RadarParser.h"

class QTimer;

class ParseWorker : public QObject
{
    Q_OBJECT

public:
    explicit ParseWorker(QObject *parent = nullptr);

public slots:
    // marks: data 中每个子批的到达时刻（串口线程打戳，见 DataArrival.h）。
    // 省略时按「现在」补一条——回放文件走的正是这条路径：字节是程序自己
    // 喂进来的，此刻就是它能对应的到达时刻。
    void enqueueData(const QByteArray &data, const QVector<ArrivalMark> &marks = {});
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
    // 排队中的一段字节 + 它的到达标记。标记的 endOffset 以本段自身为基准，
    // 合并成一大块交给解析器时才换算成合并后的偏移。
    struct PendingChunk
    {
        QByteArray bytes;
        QVector<ArrivalMark> marks;
    };

    QMutex mutex_;
    QQueue<PendingChunk> byteQueue_;
    RadarParser parser_;
    bool processScheduled_ = false;
    QElapsedTimer statsTimer_;
};
