#pragma once

#include <QByteArray>
#include <QStringList>
#include <QVector>

#include <functional>

#include "PointCloudTypes.h"

// 五路帧的「对齐后才落盘」引擎（纯内存，无 IO，单线程使用）。
//
// 语义：落盘只保留对齐后的结果 —— 一个对齐单元 = 各启用路各一帧，时刻取基准模态
// 那一帧的采集时刻。没配上的帧直接丢弃，所以四路数据文件的帧数严格相等，
// 第 i 帧就是第 i 个对齐单元，不需要再查任何索引表。
//
// 基准（锚）怎么选：自动取「实测帧率最低」的那一路 —— 它一帧的间隔最长，
// 其余各路在它一个帧周期内至少出过一帧，于是每个锚帧都能配到唯一的一组，
// 既不会漏也不会重复取同一帧。帧间隔用最近 16 个间隔的中位数估计，初值按
// 各路经验值（视频/深度 33 ms、华为 80 ms、TI 50 ms）；运行中若发现某一路
// 明显更慢（> 1.3 倍）才切换锚，避免估计抖动带来频繁切换。
//
// 怎么保证「最近邻」而不是「只能取已经到的那一帧」：锚帧 t 到达后不立刻提交，
// 而是等其余每一路都出现一帧 ts > t（说明 t 之后的帧也拿到了），此时 t 前后
// 各有一个候选，取时间差小的那个 —— 这才是真正的双向最近邻（误差上限 = 该路
// 半个帧周期，而不是一个整帧周期）。等待只会带来 1 个帧周期的写盘滞后。
//
// 配对失败的判定：某一路算出来的时间差超过「锚半帧 + 该路半帧 + 1 ms」，
// 说明那一刻它并没有真正对齐的帧（断流/掉帧），整组丢弃，不写进文件。
class SessionAligner
{
public:
    enum Channel { Video = 0, Depth = 1, Huawei = 2, Ti = 3, Infrared = 4, ChannelCount = 5 };

    // 一路的一帧。data 的具体含义按通道不同：视频=JPEG 字节流、深度=uint16
    // 小端像素、华为=整帧串口字节、TI=整帧 ADC。其余字段是落盘/统计要用的元信息。
    struct Frame
    {
        qint64 tsMs = 0;   // 该帧的采集墙钟（主机时间，ms）
        int srcIdx = 0;    // 该模态原始流里的帧号（只用于统计抽稀了多少）
        QByteArray data;

        // 视频
        int width = 0;
        int height = 0;

        // 深度
        double depthScale = 0.0;

        // 华为（点云跟着帧一起走：帧被丢，它的点云也一起丢）
        int chirpCount = 0;
        int sampleCount = 0;
        int pointCount = 0;
        qint64 sequence = 0;
        QVector<PointCloudPoint> points;

        // TI
        int dcaPackets = 0;
        bool gapFilled = false;

        // 红外：raw 用 data（int16 小端 256*192*2），width/height 记尺寸
    };

    // 一个对齐单元：四路各一帧（未启用的通道 data 为空）+ 各自的时刻误差
    struct Group
    {
        qint64 refTsMs = 0;                          // 对齐单元时刻 = 锚帧时刻
        Frame frames[ChannelCount];
        qint64 errMs[ChannelCount] = {0, 0, 0, 0, 0};   // 该路时刻 - 锚时刻（正=更晚）
        qint64 maxAbsErrMs = 0;
        QStringList warnChannels;   // 超容差的通道（非空 = 这一组不该写盘）
    };

    using Emit = std::function<void(const Group &)>;

    void reset(qint64 t0Ms);
    void setEmit(Emit e) { emit_ = std::move(e); }

    // 本次采集某一路是否有数据源。关掉的通道完全不参与配对（列留空）。
    void enable(Channel ch, bool on);
    bool enabled(Channel ch) const { return enabled_[ch]; }

    // 收到一帧。引擎可能在同一调用里连续吐出多个对齐单元（锚队列有积压时）。
    void push(Channel ch, const Frame &f);

    // 收尾：不再等「t 之后的帧」，用手上现有的帧尽量凑完锚队列，凑不齐的丢弃。
    // 返回本次 flush 吐出的组数。
    int flush();

    Channel anchor() const { return anchor_; }
    static const char *channelName(Channel ch);

    int pushedFrames(Channel ch) const { return pushed_[ch]; }    // 收到多少帧
    int droppedFrames(Channel ch) const { return dropped_[ch]; }  // 对齐时丢掉多少帧
    double periodMs(Channel ch) const { return period_[ch]; }     // 帧间隔估计
    int emittedGroups() const { return emitted_; }
    int droppedGroups() const { return droppedGroups_; }
    int anchorSwitches() const { return anchorSwitches_; }
    // 丢组原因拆分：等不到「t 之后的帧」而超时 / 某一路手上彻底没帧
    int timeoutGroups() const { return timeoutGroups_; }
    int silentChannels() const { return silentChannels_; }

private:
    void updatePeriod(Channel ch, qint64 ts);
    // force = 起采阶段刚改过「启用哪几路」，直接按默认周期重选一次，
    // 不受「新锚要有 4 个间隔样本」的限制
    void reevaluateAnchor(bool force = false);
    void trim(Channel ch);
    void pickRef();
    // 返回 true = 本次有一个结论（提交了一组或丢了一组），可以继续下一步
    bool step();
    void emitGroup();
    void dropCurrentGroup();

    Emit emit_;

    QVector<Frame> q_[ChannelCount];   // 各路待配对队列（按到达顺序 = ts 升序）
    bool enabled_[ChannelCount] = {false, false, false, false, false};
    QVector<qint64> samples_[ChannelCount]; // 最近若干帧间隔，取中位数当周期
    double period_[ChannelCount] = {0, 0, 0, 0, 0};
    qint64 lastTs_[ChannelCount] = {0, 0, 0, 0, 0};

    Channel anchor_ = ChannelCount;
    bool haveRef_ = false;
    qint64 refTs_ = 0;
    Frame refFrame_;

    qint64 latestSeenTs_ = 0;   // 四路里最新收到的时刻，用来判断「等太久了」

    int pushed_[ChannelCount] = {0, 0, 0, 0, 0};
    int dropped_[ChannelCount] = {0, 0, 0, 0, 0};
    int emitted_ = 0;
    int droppedGroups_ = 0;
    int anchorSwitches_ = 0;
    int silentChannels_ = 0;
    int timeoutGroups_ = 0;

    // 锚帧到达后，其他路迟迟给不出「t 之后的帧」就放弃这一组。500 ms 足够覆盖
    // 一次正常的丢帧重传，再久说明那一路真的断了。
    static constexpr qint64 kGiveUpMs = 500;
    // 单路待配对队列上限：正常只有 1~2 帧，积压说明某一路卡住了，留着只会吃内存
    static constexpr int kMaxQueued = 8;
    static constexpr int kMaxAnchorQueued = 32;
};
