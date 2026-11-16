#include "SessionAlign.h"

#include <algorithm>

namespace
{
// 各路帧间隔的经验初值（ms）：视频/深度 30 fps、华为 12.5 fps、TI 20 fps、
// 红外 31 fps。只用来决定「一开始谁当锚」，跑到几帧后就被实测中位数取代。
const double kDefaultPeriodMs[] = {33.0, 33.0, 80.0, 50.0, 32.0};
} // namespace

void SessionAligner::reset(qint64 t0Ms)
{
    Q_UNUSED(t0Ms);
    for (int i = 0; i < ChannelCount; ++i) {
        q_[i].clear();
        samples_[i].clear();
        enabled_[i] = false;
        period_[i] = kDefaultPeriodMs[i];
        lastTs_[i] = 0;
        pushed_[i] = 0;
        dropped_[i] = 0;
    }
    anchor_ = ChannelCount;
    haveRef_ = false;
    refTs_ = 0;
    refFrame_ = Frame();
    latestSeenTs_ = 0;
    emitted_ = 0;
    droppedGroups_ = 0;
    anchorSwitches_ = 0;
    silentChannels_ = 0;
    timeoutGroups_ = 0;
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
    // 锚 = 帧间隔最大的那一路（帧率最低）。未启用的通道不参与。
    Channel best = ChannelCount;
    double bestPeriod = 0.0;
    for (int c = 0; c < ChannelCount; ++c) {
        if (!enabled_[c] || period_[c] <= 0.0) {
            continue;
        }
        if (best == ChannelCount || period_[c] > bestPeriod) {
            best = Channel(c);
            bestPeriod = period_[c];
        }
    }
    if (best == ChannelCount) {
        anchor_ = ChannelCount;
        haveRef_ = false;
        return;
    }
    if (anchor_ == ChannelCount || force) {
        if (anchor_ != best) {
            if (haveRef_) {
                ++droppedGroups_;
                haveRef_ = false;
            }
            anchor_ = best;
        }
        return;
    }
    if (best == anchor_) {
        return;
    }
    // 换锚等于换对齐单元的节奏，代价是丢掉手头没配完的那一组，所以要求：
    // 新锚的估计已经有足够样本（>= 4 个间隔）+ 明显更慢（> 1.3 倍），
    // 免得两路帧率接近时来回切。
    if (samples_[best].size() < 4 || bestPeriod <= period_[anchor_] * 1.3) {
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

void SessionAligner::pickRef()
{
    if (anchor_ == ChannelCount) {
        return;
    }
    QVector<Frame> &v = q_[anchor_];
    if (v.isEmpty()) {
        return;
    }
    refFrame_ = v.first();
    refTs_ = refFrame_.tsMs;
    haveRef_ = true;
}

bool SessionAligner::step()
{
    if (!haveRef_) {
        pickRef();
        if (!haveRef_) {
            return false;
        }
    }
    // 等太久：这一组配不上了。顺手把「从头到尾一帧都没出过」的通道踢出本次
    // 对齐 —— 否则它会让后面每一组都在这里超时，整段采集录不到东西。
    if (latestSeenTs_ - refTs_ > kGiveUpMs) {
        dropCurrentGroup();
        return true;
    }
    for (int c = 0; c < ChannelCount; ++c) {
        if (!enabled_[c] || c == anchor_) {
            continue;
        }
        // 还没收到任何帧，或最后收到的那帧仍在 t 之前 —— 说明 t 之后的候选
        // 还没到，现在选出来的只是「前向最近邻」，误差会多出半个帧周期。
        if (q_[c].isEmpty() || q_[c].last().tsMs <= refTs_) {
            return false;
        }
    }
    emitGroup();
    return true;
}

void SessionAligner::emitGroup()
{
    Group g;
    g.refTsMs = refTs_;
    g.frames[anchor_] = refFrame_;
    g.errMs[anchor_] = 0;

    qint64 maxAbsErr = 0;
    for (int c = 0; c < ChannelCount; ++c) {
        if (c == anchor_) {
            continue;
        }
        if (!enabled_[c]) {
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
            // 这一路此刻一帧都没有：整组作废（不能拿上一组的帧顶替）
            ++droppedGroups_;
            if (!q_[anchor_].isEmpty()) {
                q_[anchor_].removeFirst();
            }
            haveRef_ = false;
            return;
        }
        g.frames[c] = *best;
        g.errMs[c] = best->tsMs - refTs_;
        maxAbsErr = qMax(maxAbsErr, qAbs(g.errMs[c]));
        // 容差 = 两路各自的半帧 + 1 ms，正好是双向最近邻的理论上限；
        // 超过说明这一刻这一路根本没有对齐的帧（断流/掉帧）。
        const double tol = period_[anchor_] * 0.5 + period_[c] * 0.5 + 1.0;
        if (double(qAbs(g.errMs[c])) > tol) {
            g.warnChannels << QString::fromLatin1(channelName(Channel(c)));
        }
    }
    g.maxAbsErrMs = maxAbsErr;

    // 超容差的组不写盘：这一组四路的时间对不上，留着只会让下游拿到错位的数据
    const bool ok = g.warnChannels.isEmpty();
    if (ok) {
        if (emit_) {
            emit_(g);
        }
        ++emitted_;
    } else {
        ++droppedGroups_;
    }

    // 消费：锚这一帧用掉了；其他路把「选中的那一帧及更早的」全部删掉，
    // 剩下的（比选中帧更晚的）留给后面的对齐单元。
    if (!q_[anchor_].isEmpty()) {
        q_[anchor_].removeFirst();
    }
    for (int c = 0; c < ChannelCount; ++c) {
        if (!enabled_[c] || c == anchor_) {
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

void SessionAligner::dropCurrentGroup()
{
    ++droppedGroups_;
    ++timeoutGroups_;
    for (int c = 0; c < ChannelCount; ++c) {
        if (!enabled_[c] || c == anchor_) {
            continue;
        }
        if (pushed_[c] == 0) {
            // 从头到尾没有过一帧（设备没接/没出数据）：退出本次对齐，
            // 免得它把每一组都拖到超时。
            enabled_[c] = false;
            ++silentChannels_;
        }
    }
    if (anchor_ != ChannelCount && !q_[anchor_].isEmpty()) {
        q_[anchor_].removeFirst();
    }
    haveRef_ = false;
    reevaluateAnchor();
}

void SessionAligner::push(Channel ch, const Frame &f)
{
    if (ch < 0 || ch >= ChannelCount || !enabled_[ch] || f.tsMs <= 0) {
        return;
    }
    latestSeenTs_ = qMax(latestSeenTs_, f.tsMs);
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
    // 收尾不再等「t 之后的帧」：剩下的锚帧直接用现有最近帧凑，误差超容差的
    // 那几组会在 emitGroup 里被判为不合格而丢弃。最多丢末尾一组的代价，
    // 换来「文件末尾不留半截」。
    for (int guard = 0; guard < 512; ++guard) {
        if (!haveRef_) {
            pickRef();
            if (!haveRef_) {
                break;
            }
        }
        bool allHave = true;
        for (int c = 0; c < ChannelCount; ++c) {
            if (!enabled_[c] || c == anchor_) {
                continue;
            }
            if (q_[c].isEmpty()) {
                allHave = false;
                break;
            }
        }
        if (!allHave) {
            // 有一路彻底没帧了，剩下的锚帧全部作废
            droppedGroups_ += q_[anchor_].size();
            q_[anchor_].clear();
            haveRef_ = false;
            break;
        }
        emitGroup();
    }
    return emitted_ - before;
}
