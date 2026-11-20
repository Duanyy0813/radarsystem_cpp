#pragma once

#include <QByteArray>
#include <QStringList>
#include <QVector>

#include <functional>

#include "PointCloudTypes.h"

// 六路帧的「对齐后才落盘」引擎（纯内存，无 IO，单线程使用）。
//
// 语义（2026-11-18 起）：**锚（默认华为雷达）的每一帧都落盘**。其余各路
// 有对齐的帧就带上，没有（缺帧/断流/超容差）就在这一组里留空 —— 不再因为
// 某一路缺帧而丢掉整个单元。写盘时缺的列写空，对应的数据文件自然少一帧；
// 下游按「该列非空的行」顺序取第 k 帧即可（CaptureReplay / check_capture 已同步）。
//
// 基准（锚）怎么选：自动取「实测帧率最低」的那一路 —— 它一帧的间隔最长，
// 其余各路在它一个帧周期内至少出过一帧，于是每个锚帧都能配到唯一的一组，
// 既不会漏也不会重复取同一帧。帧间隔用最近 16 个间隔的中位数估计，初值按
// 各路经验值（视频/深度 67 ms、华为 63 ms、TI 50 ms）；起采时可用
// setPeriodHint() 用相机实测周期校正。只在「已经出过帧」的通道里选：相机
// 晚启动 1 s 时，经验周期会让它把锚占住，真正在出帧的雷达反而降级成普通
// 通道、帧被大量裁掉（2026-11-18 踩过）。运行中若发现某一路明显更慢
// （> 1.03 倍，且两路都有 8 个以上间隔样本）就切换锚。阈值不能设得
// 太大：15 fps 相机（67 ms）只比华为（63 ms）慢 6%，按 1.3 倍判断会让锚
// 永远停在更快的华为上，误差逐帧累积后整段只剩开头几帧。
//
// 怎么保证「最近邻」而不是「只能取已经到的那一帧」：锚帧 t 到达后不立刻提交，
// 而是最多等 kWaitAfterRefMs 让其余各路出现一帧 ts > t，此时 t 前后各有一个
// 候选，取时间差小的那个 —— 这才是真正的双向最近邻（误差上限 = 该路半个帧
// 周期）。等不到（那一路断流/掉帧）就按「缺」处理，照常提交锚帧。
//
// 锚自己断流（> kStallMs 没有新帧）时换到仍活着的最慢一路继续出单元；原通道
// 不剔除，恢复后按普通通道参与配对。一直没出过帧的通道在 kStallMs 后退出
// 本次对齐（否则每组都要白等 kWaitAfterRefMs），全程在 sync.csv 里留空。
//
// 配对失败的判定（逐路）：最近邻的时间差超过「锚半帧 + 该路半帧 + 1 ms」，
// 说明那一刻它并没有真正对齐的帧，这一路在本组留空（不写、不占帧号），
// 锚帧照常落盘。
class SessionAligner
{
public:
    enum Channel
    {
        Video = 0,
        Depth = 1,
        Huawei = 2,
        Ti = 3,
        Infrared = 4,
        Sky = 5,
        ChannelCount = 6
    };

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

        // SkyRely 点云：raw 用 data（完整 55 AA 帧），分辨率随帧记录，
        // 回放时才能在不依赖设备的情况下还原 XYZ
        float rangeRes = 0.0f;
        float velRes = 0.0f;
    };

    // 一个对齐单元：锚必有一帧；其余通道 has=false 表示这一路本组缺帧
    // （数据为空、时刻/误差无意义），写盘时该列留空。
    struct Group
    {
        qint64 refTsMs = 0;                          // 对齐单元时刻 = 锚帧时刻
        Frame frames[ChannelCount];
        bool has[ChannelCount] = {false, false, false, false, false, false};
        qint64 errMs[ChannelCount] = {0, 0, 0, 0, 0, 0};   // 该路时刻 - 锚时刻（正=更晚）
        qint64 maxAbsErrMs = 0;
    };

    using Emit = std::function<void(const Group &)>;

    void reset(qint64 t0Ms);
    void setEmit(Emit e) { emit_ = std::move(e); }
    // 对齐过程中值得让现场看到的事件（通道断流被移出等）。回调在读帧线程里调用。
    void setNotice(std::function<void(const QString &)> n) { notice_ = std::move(n); }

    // 本次采集某一路是否有数据源。关掉的通道完全不参与配对（列留空）。
    void enable(Channel ch, bool on);
    bool enabled(Channel ch) const { return enabled_[ch]; }

    // 起采前给某一路上报真实帧周期（ms）。会话一开始就能按「谁最慢」选对锚，
    // 不必先错锚跑 ~0.5 s 再换锚（那段时间的对齐单元全部作废）。
    // 只在还没有实测样本时生效，之后仍由实测中位数接管。
    void setPeriodHint(Channel ch, double periodMs);

    // 雷达完整性优先：Huawei 启用且未断流时固定以它为锚（含它还没出第一帧的
    // 启动窗口）。否则更快的 Sky/红外先出帧时会把锚抢走（Sky 40 ms 锚会让
    // 63 ms 的华为帧在组间被裁掉），要等 ~0.5 s 攒够样本才换回华为。
    void setPreferRadarAnchor(bool on);

    // 收到一帧。引擎可能在同一调用里连续吐出多个对齐单元（锚队列有积压时）。
    void push(Channel ch, const Frame &f);

    // 收尾：不再等「t 之后的帧」，用手上现有的帧尽量凑完锚队列，凑不齐的丢弃。
    // 返回本次 flush 吐出的组数。
    int flush();

    Channel anchor() const { return anchor_; }
    static const char *channelName(Channel ch);

    int pushedFrames(Channel ch) const { return pushed_[ch]; }    // 收到多少帧
    int droppedFrames(Channel ch) const { return dropped_[ch]; }  // 对齐时丢掉多少帧
    // 该路在多少组里「缺帧」（没候选 / 超容差），这些组的该列留空
    int missingFrames(Channel ch) const { return missing_[ch]; }
    double periodMs(Channel ch) const { return period_[ch]; }     // 帧间隔估计
    int emittedGroups() const { return emitted_; }
    int droppedGroups() const { return droppedGroups_; }
    int anchorSwitches() const { return anchorSwitches_; }
    int silentChannels() const { return silentChannels_; }

private:
    void updatePeriod(Channel ch, qint64 ts);
    // force = 起采阶段刚改过「启用哪几路」，直接按默认周期重选一次，
    // 不受「新锚要有 4 个间隔样本」的限制
    void reevaluateAnchor(bool force = false);
    void trim(Channel ch);
    bool pickRef();
    // 返回 true = 本次有一个结论（提交了一组），可以继续下一步
    bool step();
    void emitGroup();
    // 断流处理：从未出过帧的通道停用（否则每组都要白等 kWaitAfterRefMs）；
    // 当前锚断流时换到仍活着的最慢一路继续出单元。断流的通道不剔除 ——
    // 恢复后按普通通道参与配对，缺帧期间那些组的该列留空。
    bool dropStalledChannels();
    bool isStalled(Channel ch) const;

    Emit emit_;
    std::function<void(const QString &)> notice_;

    QVector<Frame> q_[ChannelCount];   // 各路待配对队列（按到达顺序 = ts 升序）
    bool enabled_[ChannelCount] = {false, false, false, false, false, false};
    QVector<qint64> samples_[ChannelCount]; // 最近若干帧间隔，取中位数当周期
    double period_[ChannelCount] = {0, 0, 0, 0, 0, 0};
    qint64 lastTs_[ChannelCount] = {0, 0, 0, 0, 0, 0};

    Channel anchor_ = ChannelCount;
    bool haveRef_ = false;
    // 见 setPreferRadarAnchor()。只在录制到雷达（saveRadar/savePoints）时打开。
    bool preferRadarAnchor_ = false;
    qint64 refTs_ = 0;
    Frame refFrame_;

    qint64 startTs_ = 0;        // 本次采集起点，用来判断「一直没有帧」
    qint64 latestSeenTs_ = 0;   // 四路里最新收到的时刻，用来判断「等太久了」

    int pushed_[ChannelCount] = {0, 0, 0, 0, 0, 0};
    int dropped_[ChannelCount] = {0, 0, 0, 0, 0, 0};
    int emitted_ = 0;
    int droppedGroups_ = 0;
    int anchorSwitches_ = 0;
    int silentChannels_ = 0;
    int missing_[ChannelCount] = {0, 0, 0, 0, 0, 0};  // 各路「缺帧」的组数

    // 锚帧到达后最多等这么久，让其余各路出现「t 之后」的帧以便做双向最近邻；
    // 等不到就按缺帧提交锚帧（宁可缺一路，也不丢雷达帧）。150 ms 覆盖
    // 30 fps 相机的 4~5 帧 / 15 fps 相机的 2 帧，正常情况不等满。
    static constexpr qint64 kWaitAfterRefMs = 150;
    // 某一路已经出过帧、但最新一帧比其它通道落后这么久：判定为断流。
    // 2 s 足够覆盖一次正常的驱动/传输卡顿。
    static constexpr qint64 kStallMs = 2000;
    // 单路待配对队列上限：正常只有 1~2 帧，积压说明某一路卡住了，留着只会吃内存
    static constexpr int kMaxQueued = 8;
    // 锚队列要能兜住一次 kStallMs 内的积压（断流判定前每组最多等 150 ms）
    static constexpr int kMaxAnchorQueued = 64;
};
