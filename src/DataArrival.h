#pragma once

#include <QMetaType>
#include <QVector>
#include <QtGlobal>

// 一批串口字节的到达时刻标记。
//
// 雷达帧的时间戳在语义上必须是「该帧原始数据被主机接收完成的时刻」，而不是
// 「解析出这一帧的时刻」——后者把串口聚合窗口、跨线程排队、解析耗时全算进了
// 时间戳里，既偏晚又随负载抖动，和摄像头帧的时间戳（回调时刻）也不在同一
// 基准上。做法是：串口线程每次 readAll() 回来立刻给这批字节打一个墙钟戳，
// 把戳随字节一路带到解析器，解析器按「帧尾字节落在哪一批」查出该批的到达
// 时刻，作为这一帧的时间戳。
//
// endOffset 是「这一批结束后，本条数据流里的累计字节数」，从 0 递增。
// 解析器据此把批次边界换算成帧尾字节的绝对位置。
struct ArrivalMark
{
    qint64 endOffset = 0;   // 本批结束后的累计字节数（不含本批之前的数据）
    qint64 arrivedMs = 0;   // 本批字节被驱动报告可读、readAll() 返回时的墙钟毫秒
};

Q_DECLARE_METATYPE(ArrivalMark)
Q_DECLARE_METATYPE(QVector<ArrivalMark>)
