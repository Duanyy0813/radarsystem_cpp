#include "SessionSync.h"

#include <QDir>
#include <QFile>
#include <QStringList>

#include <algorithm>

namespace
{
QString num(qint64 v)
{
    return QString::number(v);
}
} // namespace

void SessionSyncCollector::reset()
{
    QMutexLocker lock(&mutex_);
    for (QVector<Frame> &v : ch_) {
        v.clear();
    }
}

void SessionSyncCollector::note(Channel ch, int idx, qint64 tsMs)
{
    if (ch < 0 || ch >= ChannelCount) {
        return;
    }
    QMutexLocker lock(&mutex_);
    QVector<Frame> &v = ch_[ch];
    // 同一帧号重复上报（重试/重放）只留第一次，免得对齐表里出现两个候选
    if (!v.isEmpty() && v.last().idx == idx) {
        return;
    }
    v.append(Frame{idx, tsMs});
}

int SessionSyncCollector::count(Channel ch) const
{
    if (ch < 0 || ch >= ChannelCount) {
        return 0;
    }
    QMutexLocker lock(&mutex_);
    return ch_[ch].size();
}

QVector<SessionSyncCollector::Frame> SessionSyncCollector::frames(Channel ch) const
{
    if (ch < 0 || ch >= ChannelCount) {
        return {};
    }
    QMutexLocker lock(&mutex_);
    return ch_[ch];
}

const char *SessionSyncCollector::channelName(Channel ch)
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
    default:
        return "?";
    }
}

int SessionSyncCollector::writeIndex(const QString &dirPath, qint64 t0Ms, QString *error) const
{
    // 快照（调用时两个写线程都已收尾，这里加锁只是防御）
    QVector<Frame> data[ChannelCount];
    {
        QMutexLocker lock(&mutex_);
        for (int i = 0; i < ChannelCount; ++i) {
            data[i] = ch_[i];
        }
    }

    // 各写线程都是按到达顺序追加的，理论上已经有序；排一次确保二分查找成立
    for (QVector<Frame> &v : data) {
        std::sort(v.begin(), v.end(),
                  [](const Frame &a, const Frame &b) { return a.tsMs < b.tsMs; });
    }

    // 基准模态（锚）：华为雷达是采集的时钟驱动，它的一帧就是对齐表的一行；
    // 没有华为（没接串口）时退到 TI，再退到视频 —— 保证「只开一路」也能出表。
    const Channel order[] = {Huawei, Ti, Video, Depth};
    Channel anchor = ChannelCount;
    for (Channel c : order) {
        if (!data[c].isEmpty()) {
            anchor = c;
            break;
        }
    }
    if (anchor == ChannelCount) {
        return 0; // 四路都没有帧，不建空表
    }

    // 各模态的中位帧间隔：用来判断「这一帧的时间差是不是正常范围」。
    // 正常最近邻匹配的误差上限 = 锚半帧 + 该模态半帧；超出说明该模态掉帧/断流。
    double period[ChannelCount] = {0, 0, 0, 0};
    for (int i = 0; i < ChannelCount; ++i) {
        const QVector<Frame> &v = data[i];
        if (v.size() < 3) {
            continue;
        }
        QVector<qint64> d;
        d.reserve(v.size() - 1);
        for (int k = 1; k < v.size(); ++k) {
            d.append(v.at(k).tsMs - v.at(k - 1).tsMs);
        }
        std::sort(d.begin(), d.end());
        period[i] = double(d.at(d.size() / 2));
    }

    // 最近邻：v 按 ts 升序，取时间差绝对值最小的那一帧
    auto nearest = [](const QVector<Frame> &v, qint64 tsMs, int *outIdx) -> qint64 {
        if (v.isEmpty()) {
            return 0;
        }
        const auto it = std::lower_bound(v.cbegin(), v.cend(), tsMs,
                                         [](const Frame &f, qint64 t) { return f.tsMs < t; });
        const int hi = int(it - v.cbegin());
        int best = -1;
        qint64 bestDiff = 0;
        for (int cand : {hi - 1, hi}) {
            if (cand < 0 || cand >= v.size()) {
                continue;
            }
            const qint64 diff = qAbs(v.at(cand).tsMs - tsMs);
            if (best < 0 || diff < bestDiff) {
                best = cand;
                bestDiff = diff;
            }
        }
        *outIdx = best;
        return v.at(best).tsMs - tsMs;
    };

    QDir dir(dirPath);
    const QString path = dir.filePath(QStringLiteral("sync.csv"));
    QFile file(path);
    if (!file.open(QIODevice::WriteOnly | QIODevice::Text | QIODevice::Truncate)) {
        if (error) {
            *error = file.errorString();
        }
        return -1;
    }

    // 一列一个含义，缺的模态留空（不是 0 —— 0 会被误读成"第 0 帧"）。
    //   *Idx      该模态数据文件里的原始帧号（与 *_timestamps.csv 的 frameIdx 一致）
    //   *OffsetMs 该帧采集时刻相对会话 t0 的偏移
    //   *ErrMs    该帧时刻 - 基准帧时刻（正 = 该模态这一帧比基准晚）
    // 基准（refModality）那一路的 ErrMs 恒为 0。
    QStringList lines;
    lines << QStringLiteral(
        "pairIdx,refModality,refIdx,refTsMs,refOffsetMs,"
        "videoIdx,videoOffsetMs,videoErrMs,"
        "depthIdx,depthOffsetMs,depthErrMs,"
        "huaweiIdx,huaweiOffsetMs,huaweiErrMs,"
        "tiIdx,tiOffsetMs,tiErrMs,maxAbsErrMs,flag");

    const QVector<Frame> &anchorFrames = data[anchor];
    for (int p = 0; p < anchorFrames.size(); ++p) {
        const Frame ref = anchorFrames.at(p);
        QStringList row;
        row << num(p) << QString::fromLatin1(channelName(anchor)) << num(ref.idx)
            << num(ref.tsMs) << num(ref.tsMs - t0Ms);

        qint64 maxAbsErr = 0;
        bool warn = false;
        QStringList warnChannels;

        for (int c = 0; c < ChannelCount; ++c) {
            if (data[c].isEmpty()) {
                row << QString() << QString() << QString();
                continue;
            }
            int idx = -1;
            const qint64 err = nearest(data[c], ref.tsMs, &idx);
            const Frame hit = data[c].at(idx);
            row << num(hit.idx) << num(hit.tsMs - t0Ms) << num(err);

            if (c == anchor) {
                continue;
            }
            maxAbsErr = qMax(maxAbsErr, qAbs(err));
            // 容差 = 两路各自的半帧周期 + 1 ms（最近邻匹配的天然上限）；
            // 帧周期未知（帧数 < 3）时不判，免得小样本误报
            if (period[anchor] > 0 && period[c] > 0) {
                const double tol = period[anchor] * 0.5 + period[c] * 0.5 + 1.0;
                if (double(qAbs(err)) > tol) {
                    warn = true;
                    warnChannels << QString::fromLatin1(channelName(Channel(c)));
                }
            }
        }

        row << num(maxAbsErr);
        if (warn) {
            // 说明该模态这一刻没有真正对齐的帧（掉帧/断流），下游取这一帧要谨慎
            row << QStringLiteral("warn:") + warnChannels.join(QLatin1Char('+'));
        } else {
            row << QStringLiteral("ok");
        }
        lines << row.join(QLatin1Char(','));
    }

    QByteArray out;
    out.reserve(lines.size() * 96);
    for (const QString &line : lines) {
        out += line.toUtf8();
        out += '\n';
    }
    const bool ok = file.write(out) == out.size();
    file.close();
    if (!ok) {
        if (error) {
            *error = file.errorString();
        }
        return -1;
    }
    return anchorFrames.size();
}
