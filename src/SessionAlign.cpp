#include "SessionAlign.h"

#include <algorithm>

namespace
{
// 各路帧间隔的经验初值（ms）：视频/深度默认 15 fps、华为约 15.8 fps（一帧
// 63 ms）、TI 20 fps、红外 31 fps、SkyRely 约 25 fps。只用来决定「一开始谁
// 当锚」，跑到几帧后就被实测中位数取代。
// 视频必须按现场默认档位给初值：写成 33 会把 15 fps 的相机误当成快通道，锚
// 落到更快的华为上，误差每帧累积 3~4 ms，十几帧后超过容差，整段只剩开头几帧。
const double kDefaultPeriodMs[] = {67.0, 67.0, 63.0, 50.0, 32.0, 40.0};

// 「雷达优先」的启动宽限：雷达一帧都还没到（串口刚连/刚上电）时最多等
// 这么久；超过就按普通规则选锚，避免雷达沉默时整段录不到其他通道。
// 雷达之后恢复出帧会立刻切回华为锚。
constexpr qint64 kRadarAnchorGraceMs = 500;

// 起采缓冲窗口：点击开始后先在各路队列里攒一小段，等每一路都出过帧再提交
// 第 0 组。这样第 0 组就用「时间上最近」的帧配对，而不是「谁先到谁说了算」；
// 相机解码（+45 ms）、雷达串口组帧（+60 ms）这类链路延迟不会再让某一路
// 在第 0 组留空。窗口有上限，不会因为某一路真的没接而一直等。
constexpr qint64 kStartupWindowMs = 250;
} // namespace

void SessionAligner::reset(qint64 t0Ms)
{
    for (int i = 0; i < ChannelCount; ++i) {
        q_[i].clear();
        samples_[i].clear();
        enabled_[i] = false;
        period_[i] = kDefaultPeriodMs[i];
        lastTs_[i] = 0;
        pushed_[i] = 0;
        dropped_[i] = 0;
        missing_[i] = 0;
    }
    anchor_ = ChannelCount;
    haveRef_ = false;
    refTs_ = 0;
    refFrame_ = Frame();
    startTs_ = t0Ms;
    startTs_ = t0Ms;
    latestSeenTs_ = 0;
    emitted_ = 0;
    droppedGroups_ = 0;
    anchorSwitches_ = 0;
    silentChannels_ = 0;
}

void SessionAligner::setPeriodHint(Channel ch, double periodMs)
{
    if (ch < 0 || ch >= ChannelCount || periodMs <= 0.0) {
        return;
    }
    // 已有实测样本就不覆盖：中位数比任何外部提示都准
    if (!samples_[ch].isEmpty()) {
        return;
    }
    period_[ch] = periodMs;
    reevaluateAnchor(true);
}

void SessionAligner::setPreferRadarAnchor(bool on)
{
    if (preferRadarAnchor_ == on) {
        return;
    }
    preferRadarAnchor_ = on;
    reevaluateAnchor(true);
}

void SessionAligner::enable(Channel ch, bool on)
{
    if (ch < 0 || ch >= ChannelCount) {
        return;
    }
    enabled_[ch] = on;
    if (!on) {
        q_[ch].clear();
    }
    // 刚改过启用集合，锚要按现有的周期估计重选一次。否则第一次 enable(Video)
    // 时只有它一路可用，锚就被定成 Video，后面启用 80 ms 的华为也不会改回来。
    reevaluateAnchor(true);
}

const char *SessionAligner::channelName(Channel ch)
{
    switch (ch) {
    case Video:
        return "video";
    case Depth:
        return "depth";
    case Huawei:
        return "huawei";
    case Ti:
        return "ti";
    case Infrared:
        return "infrared";
    case Sky:
        return "sky";
    default:
        return "?";
    }
}

void SessionAligner::updatePeriod(Channel ch, qint64 ts)
{
    if (lastTs_[ch] > 0) {
        const qint64 d = ts - lastTs_[ch];
        // 只收合理的间隔；一次几百 ms 的空洞是断流，不算「这一路的帧周期」
        if (d > 0 && d < 2000) {
            samples_[ch].append(d);
            if (samples_[ch].size() > 16) {
                samples_[ch].removeFirst();
            }
        }
    }
    lastTs_[ch] = ts;

    if (samples_[ch].isEmpty()) {
        return;
    }
    QVector<qint64> sorted = samples_[ch];
    std::sort(sorted.begin(), sorted.end());
    period_[ch] = double(sorted.at(sorted.size() / 2));
    reevaluateAnchor();
}

void SessionAligner::reevaluateAnchor(bool force)
{
    // 锚 = 帧间隔最大的那一路（帧率最低）。未启用的通道不参与；断流的通道
    // 也不参与（否则它靠旧的周期估计一直占着锚，出不了任何单元）。
    // 只要有一路真的出过帧，就只在这些「出过帧」的通道里选：默认周期表只是
    // 经验值，把还没启动的设备（比如晚 1 s 才出图的相机）当成锚，会让真正
    // 在出帧的那一路降级成普通通道、帧被大量裁掉。
    bool anyPushed = false;
    for (int c = 0; c < ChannelCount; ++c) {
        if (enabled_[c] && pushed_[c] > 0) {
            anyPushed = true;
            break;
        }
    }
    Channel best = ChannelCount;
    double bestPeriod = 0.0;
    for (int c = 0; c < ChannelCount; ++c) {
        if (!enabled_[c] || period_[c] <= 0.0 || isStalled(Channel(c))) {
            continue;
        }
        if (anyPushed && pushed_[c] <= 0) {
            continue;
        }
        if (best == ChannelCount || period_[c] > bestPeriod) {
            best = Channel(c);
            bestPeriod = period_[c];
        }
    }
    // 雷达完整性优先：华为启用且没断流时，锚固定为华为（它还没出第一帧的
    // 启动窗口内也算）。否则 25 fps 的 Sky（40 ms）先出帧会把锚抢走，
    // 63 ms 的华为帧在组间被裁掉，要等攒够 8 个样本才切回来（实测前 12 组
    // 锚在 sky、丢了 3 帧雷达）。华为真断流后 isStalled 为真，这里自动让位；
    // 雷达一直没帧超过 kRadarAnchorGraceMs 也按普通规则选，防止整段录不到
    // 其他通道（雷达恢复出帧后会被 preferSwitch 立刻切回）。
    const bool withinStartup =
        latestSeenTs_ <= 0 || latestSeenTs_ - startTs_ < kRadarAnchorGraceMs;
    const bool preferRadar = preferRadarAnchor_ && enabled_[Huawei]
                             && !isStalled(Huawei)
                             && (pushed_[Huawei] > 0 || withinStartup);
    if (preferRadar) {
        best = Huawei;
        bestPeriod = period_[Huawei];
    }
    if (best == ChannelCount) {
        // 当下没有可用的通道（全部断流）：保持现状，等下一帧再判
        if (anchor_ == ChannelCount || !enabled_[anchor_]) {
            anchor_ = ChannelCount;
            haveRef_ = false;
        }
        return;
    }
    // 锚还没出过一帧（设备晚启动/根本没接）：直接换到真正在出帧的一路，
    // 不能等它攒够 8 个间隔样本 —— 那段时间它的帧会被当成普通通道大量裁掉。
    const bool anchorSilent = anchor_ != ChannelCount && pushed_[anchor_] == 0;
    // 雷达优先时不等「新锚慢 3% + 两路各 8 个样本」：华为一恢复就立刻切回，
    // 否则恢复前那 ~0.5 s 的雷达帧仍会被更快的锚裁掉。
    const bool preferSwitch = preferRadar && anchor_ != ChannelCount
                              && anchor_ != Huawei;
    if (anchor_ == ChannelCount || force || anchorSilent || preferSwitch) {
        if (anchor_ != best) {
            if (haveRef_) {
                ++droppedGroups_;
                haveRef_ = false;
            }
            anchor_ = best;
            if (anchorSilent || preferSwitch) {
                ++anchorSwitches_;
            }
        }
        return;
    }
    if (best == anchor_) {
        return;
    }
    // 换锚等于换对齐单元的节奏，代价是丢掉手头没配完的那一组。要求两路都
    // 有足够样本，且新锚确实更慢。1.03 倍即可：15 fps 相机（67 ms）与华为
    // （63 ms）只差 6%，原来要求慢 1.3 倍，导致锚永远停在更快的华为上，误差
    // 逐帧累积后整段只剩开头几帧。
    if (samples_[best].size() < 8 || samples_[anchor_].size() < 8
        || bestPeriod <= period_[anchor_] * 1.03) {
        return;
    }
    if (haveRef_) {
        ++droppedGroups_;
        haveRef_ = false;
    }
    anchor_ = best;
    ++anchorSwitches_;
    // 换了锚，旧锚队列里的帧全都不再是「对齐单元」的驱动者，但要留着让它们
    // 作为普通通道参与配对 —— 所以只清空"待当锚用"的那个游标，队列本身不动。
    for (int c = 0; c < ChannelCount; ++c) {
        trim(Channel(c));
    }
}

void SessionAligner::trim(Channel ch)
{
    QVector<Frame> &v = q_[ch];
    if (v.isEmpty()) {
        return;
    }
    const int cap = (ch == anchor_) ? kMaxAnchorQueued : kMaxQueued;
    int earliest = qMax(0, v.size() - cap);
    if (ch != anchor_ && haveRef_) {
        // 只保留「t 之前最近的一帧」和「t 之后最近的一帧」：更早的不会被选中，
        // 更晚的要留给后面的对齐单元，所以只有第一个 ts > refTs_ 之前的那一帧
        // 是有用的（它可能是 t 之前最近的候选）。
        int firstAfter = -1;
        for (int i = 0; i < v.size(); ++i) {
            if (v.at(i).tsMs > refTs_) {
                firstAfter = i;
                break;
            }
        }
        if (firstAfter > 0) {
            earliest = qMax(earliest, firstAfter - 1);
        }
    }
    if (earliest <= 0) {
        return;
    }
    for (int i = 0; i < earliest; ++i) {
        ++dropped_[ch];
    }
    v.remove(0, earliest);
}

bool SessionAligner::pickRef()
{
    if (anchor_ == ChannelCount) {
        return false;
    }
    QVector<Frame> &v = q_[anchor_];
    if (v.isEmpty()) {
        return false;
    }
    refFrame_ = v.first();
    refTs_ = refFrame_.tsMs;
    haveRef_ = true;
    return true;
}

bool SessionAligner::step()
{
    // 先处理断流：从未出过帧的通道停用；锚断流则换基准，让录制继续。
    dropStalledChannels();
    if (!haveRef_) {
        pickRef();
        if (!haveRef_) {
            return false;
        }
    }
    // 其余各路最多再等 kWaitAfterRefMs，让最近邻能拿到「t 之后」的候选。
    // 等不到也不丢锚帧：那一路在本组留空，照常提交（雷达完整性优先）。
    // 已经断流（> kStallMs 没有新帧）的通道不再参与等待：它等不来新帧，只会
    // 把每一组都拖满 150 ms，锚队列积压到上限后反而开始丢锚帧。
    bool allReady = true;
    for (int c = 0; c < ChannelCount; ++c) {
        if (!enabled_[c] || c == anchor_ || isStalled(Channel(c))) {
            continue;
        }
        if (q_[c].isEmpty() || q_[c].last().tsMs <= refTs_) {
            allReady = false;
            break;
        }
    }
    // 起采第一组给更长的缓冲窗口：等各路把第一帧都送进队列，再用最近邻
    // 选帧。之后的组仍按 150 ms（锚周期短，等不起太久）。
    const qint64 waitMs = emitted_ == 0 ? kStartupWindowMs : kWaitAfterRefMs;
    if (!allReady && latestSeenTs_ - refTs_ < waitMs) {
        return false;
    }
    emitGroup();
    return true;
}

void SessionAligner::emitGroup()
{
    Group g;
    g.refTsMs = refTs_;
    g.frames[anchor_] = refFrame_;
    g.has[anchor_] = true;
    g.errMs[anchor_] = 0;

    qint64 maxAbsErr = 0;
    for (int c = 0; c < ChannelCount; ++c) {
        if (c == anchor_ || !enabled_[c]) {
            continue;
        }
        // 队列短（<= 8），线性扫一眼就是最近的
        const Frame *best = nullptr;
        qint64 bestDiff = 0;
        for (const Frame &f : q_[c]) {
            const qint64 diff = qAbs(f.tsMs - refTs_);
            if (!best || diff < bestDiff) {
                best = &f;
                bestDiff = diff;
            }
        }
        if (!best) {
            ++missing_[c];   // 这一路此刻一帧都没有：本组留空
            continue;
        }
        // 容差 = 两路各自的半帧 + 1 ms，正好是双向最近邻的理论上限；
        // 超过说明这一刻这一路根本没有对齐的帧（断流/掉帧）—— 宁可缺这一路，
        // 也不拿错位的帧充数，更不丢锚帧。
        const double tol = period_[anchor_] * 0.5 + period_[c] * 0.5 + 1.0;
        if (double(qAbs(bestDiff)) > tol) {
            ++missing_[c];
            continue;
        }
        g.frames[c] = *best;
        g.has[c] = true;
        g.errMs[c] = best->tsMs - refTs_;
        maxAbsErr = qMax(maxAbsErr, qAbs(g.errMs[c]));
    }
    g.maxAbsErrMs = maxAbsErr;

    if (emit_) {
        emit_(g);
    }
    ++emitted_;

    // 消费：锚这一帧用掉了；有值的通道把「选中的那一帧及更早的」删掉，
    // 剩下的留给后面的对齐单元。缺帧的通道不动队列（可能只是还没到）。
    if (!q_[anchor_].isEmpty()) {
        q_[anchor_].removeFirst();
    }
    for (int c = 0; c < ChannelCount; ++c) {
        if (!enabled_[c] || c == anchor_ || !g.has[c]) {
            continue;
        }
        const qint64 cut = g.frames[c].tsMs;
        int popped = 0;
        while (!q_[c].isEmpty() && q_[c].first().tsMs <= cut) {
            q_[c].removeFirst();
            ++popped;
        }
        // 选中的那一帧是被「用掉」而不是被丢弃，扣除它
        dropped_[c] += qMax(0, popped - 1);
    }
    haveRef_ = false;
}

bool SessionAligner::isStalled(Channel ch) const
{
    if (ch < 0 || ch >= ChannelCount || !enabled_[ch]) {
        return false;
    }
    if (pushed_[ch] <= 0) {
        // 一直没出过帧：起采后过了 kStallMs 就当作断流
        return startTs_ > 0 && latestSeenTs_ > 0 && latestSeenTs_ - startTs_ > kStallMs;
    }
    return lastTs_[ch] > 0 && latestSeenTs_ - lastTs_[ch] > kStallMs;
}

bool SessionAligner::dropStalledChannels()
{
    if (latestSeenTs_ <= 0) {
        return false;
    }
    bool changed = false;
    for (int c = 0; c < ChannelCount; ++c) {
        if (!enabled_[c] || pushed_[c] > 0 || !isStalled(Channel(c))) {
            continue;
        }
        // 从头到尾没有过一帧（设备没接/没出数据）：退出本次对齐，免得每组
        // 都要把「等 t 之后的帧」白等满 kWaitAfterRefMs。列一直留空。
        enabled_[c] = false;
        ++silentChannels_;
        changed = true;
        if (notice_) {
            notice_(QStringLiteral("[对齐] %1 开始后一直没有帧，已退出本次对齐")
                        .arg(QString::fromLatin1(channelName(Channel(c)))));
        }
    }
    // 锚断流或被停用：换到仍活着的最慢一路继续出单元。断流的通道保持启用，
    // 恢复后按普通通道参与配对；它断流期间的组在该列留空，已有帧不受影响。
    const bool anchorLost = anchor_ != ChannelCount
                            && (!enabled_[anchor_] || isStalled(anchor_));
    if (anchorLost) {
        Channel best = ChannelCount;
        for (int c = 0; c < ChannelCount; ++c) {
            const auto ch = Channel(c);
            if (ch == anchor_ || !enabled_[c] || isStalled(ch)) {
                continue;
            }
            if (best == ChannelCount || period_[c] > period_[best]) {
                best = ch;
            }
        }
        if (best != ChannelCount) {
            const Channel old = anchor_;
            anchor_ = best;
            haveRef_ = false;
            ++anchorSwitches_;
            changed = true;
            if (notice_) {
                notice_(QStringLiteral("[对齐] %1 不再出帧（收 %2 帧），改以 %3 为锚继续出单元")
                            .arg(QString::fromLatin1(channelName(old)))
                            .arg(pushed_[old])
                            .arg(QString::fromLatin1(channelName(best))));
            }
        }
    }
    return changed;
}

void SessionAligner::push(Channel ch, const Frame &f)
{
    if (ch < 0 || ch >= ChannelCount || !enabled_[ch] || f.tsMs <= 0) {
        return;
    }
    latestSeenTs_ = qMax(latestSeenTs_, f.tsMs);
    if (startTs_ <= 0) {
        startTs_ = f.tsMs;
    }
    ++pushed_[ch];
    updatePeriod(ch, f.tsMs);
    q_[ch].append(f);
    trim(ch);

    // 一次 push 可能连带吐出多组（锚队列积压时逐个消化）
    for (int guard = 0; guard < 256; ++guard) {
        if (!step()) {
            break;
        }
    }
}

int SessionAligner::flush()
{
    if (anchor_ == ChannelCount) {
        return 0;
    }
    const int before = emitted_;
    // 收尾不再等「t 之后的帧」：剩下的锚帧全部提交，其余各路用手上已有的帧
    // 做最近邻，凑不上的（没帧/超容差）在该组留空。锚帧一帧都不丢。
    for (int guard = 0; guard < 4096; ++guard) {
        if (!haveRef_ && !pickRef()) {
            break;
        }
        emitGroup();
    }
    return emitted_ - before;
}
