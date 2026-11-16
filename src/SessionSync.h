#pragma once

#include <QMutex>
#include <QString>
#include <QVector>

// 一次会话的帧索引收集器：四路（视频 / 深度 / 华为雷达 / TI 雷达）每落一帧，
// 就往这里记一条「帧号 + 采集墙钟」。收尾时用它生成 sync.csv。
//
// 为什么要单独收集：四路的写盘分在两个线程里（record-writer 写视频/深度/华为，
// iwr6843-writer 写 TI），谁也看不到另外几路的帧号。而对齐表需要「同一时刻四路
// 各有第几帧」，所以在每个写线程落帧的当口顺手记一笔 —— 只有两次整数赋值，
// 加锁代价可以忽略（30 fps 的视频 + 20 fps 的 TI 合计每秒 50 次）。
//
// 约定：帧号就是该模态自己那个数据文件里的序号（0 起、连续），
// 与对应的 *_timestamps.csv 的 frameIdx 完全一致。
class SessionSyncCollector
{
public:
    enum Channel { Video = 0, Depth = 1, Huawei = 2, Ti = 3, ChannelCount = 4 };

    struct Frame
    {
        int idx = 0;      // 该模态数据文件中的帧号
        qint64 tsMs = 0;  // 采集墙钟（主机时间，ms）
    };

    void reset();
    void note(Channel ch, int idx, qint64 tsMs);

    int count(Channel ch) const;
    QVector<Frame> frames(Channel ch) const;

    // 写 sync.csv。t0Ms = 会话起点（session.json 的 t0Ms），偏移 = tsMs - t0Ms。
    // 返回写出的对齐行数；0 = 本次没有任何模态的帧（不建文件）；
    // -1 = 打不开文件（error 里有原因）。
    int writeIndex(const QString &dirPath, qint64 t0Ms, QString *error = nullptr) const;

    // "video" / "depth" / "huawei" / "ti"，用于 csv 与日志
    static const char *channelName(Channel ch);

private:
    mutable QMutex mutex_;
    QVector<Frame> ch_[ChannelCount];
};
