// 起锚回归测试：六路同时采集时，雷达（Huawei）必须在第 0 组就当锚，
// 且雷达帧一帧不丢。复现 2026-11-19 真机现象：25 fps 的 Sky 先出帧时
// 锚被抢走，63 ms 的华为帧在组间被裁掉，约 12 组后才切回华为。
//
// 编译（MSYS2 UCRT64）：
//   PATH=/c/msys64/ucrt64/bin:$PATH g++ -std=c++17 -O2 tools/align_anchor_test.cpp \
//       src/SessionAlign.cpp -I src $(pkg-config --cflags --libs Qt6Core) \
//       -o build_lite/align_anchor_test.exe
#include "SessionAlign.h"

#include <algorithm>
#include <cstdio>
#include <vector>

namespace
{
struct Event
{
    qint64 arrival;
    qint64 ts;
    int ch;
};

struct Result
{
    int groups = 0;
    QVector<QString> anchors;
    int missing[SessionAligner::ChannelCount] = {};
    bool firstMissing[SessionAligner::ChannelCount] = {};
    int huaweiFrames = 0;
};

Result simulate(bool preferRadar, bool radarPresent = true)
{
    SessionAligner aligner;
    Result r;
    const qint64 t0 = 1795100000000LL;
    aligner.reset(t0);
    aligner.setPreferRadarAnchor(preferRadar);
    aligner.setPeriodHint(SessionAligner::Video, 66.7);
    aligner.setPeriodHint(SessionAligner::Depth, 66.7);
    aligner.enable(SessionAligner::Video, true);
    aligner.enable(SessionAligner::Depth, true);
    aligner.enable(SessionAligner::Huawei, true);
    aligner.enable(SessionAligner::Ti, false);
    aligner.enable(SessionAligner::Infrared, true);
    aligner.enable(SessionAligner::Sky, true);
    aligner.setEmit([&aligner, &r](const SessionAligner::Group &g) {
        const bool first = (r.groups == 0);
        ++r.groups;
        r.anchors.append(QString::fromLatin1(
            SessionAligner::channelName(aligner.anchor())));
        for (int c = 0; c < SessionAligner::ChannelCount; ++c) {
            if (aligner.enabled(SessionAligner::Channel(c)) && !g.has[c]) {
                ++r.missing[c];
                if (first) {
                    r.firstMissing[c] = true;
                }
            }
        }
    });

    // 真机节奏：Sky 25 fps、红外 31 fps 先出帧；视频/深度 15 fps、
    // 华为 15.8 fps。到达顺序按采集链路延迟错开：Sky/红外基本实时，
    // 相机经解码 + 转换约 +45 ms，华为串口组帧 + 解析约 +60 ms ——
    // 所以 Sky 的第二帧会先于华为/视频的第一帧到达（真机抢锚的根因）。
    std::vector<Event> ev;
    auto add = [&ev, t0](int ch, qint64 first, qint64 period, qint64 end,
                         qint64 latency) {
        for (qint64 t = t0 + first; t <= t0 + end; t += period) {
            ev.push_back({t + latency, t, ch});
        }
    };
    add(SessionAligner::Sky, 5, 40, 1500, 0);
    add(SessionAligner::Infrared, 10, 32, 1500, 0);
    add(SessionAligner::Video, 7, 67, 1500, 45);
    add(SessionAligner::Depth, 7, 67, 1500, 45);
    if (radarPresent) {
        add(SessionAligner::Huawei, 20, 63, 1500, 60);
    }
    std::stable_sort(ev.begin(), ev.end(),
                     [](const Event &a, const Event &b) {
                         return a.arrival < b.arrival;
                     });

    for (const Event &e : ev) {
        SessionAligner::Frame f;
        f.tsMs = e.ts;
        f.data = QByteArray(1, 'x');
        f.width = 640;
        f.height = 480;
        if (e.ch == SessionAligner::Huawei) {
            ++r.huaweiFrames;
        }
        aligner.push(SessionAligner::Channel(e.ch), f);
    }
    aligner.flush();
    return r;
}

void report(const char *tag, const Result &r)
{
    int anchorChanges = 0;
    for (int i = 1; i < r.anchors.size(); ++i) {
        if (r.anchors[i] != r.anchors[i - 1]) {
            ++anchorChanges;
        }
    }
    std::printf("%s: 组=%d 首锚=%s 华为缺组=%d 切换=%d 镜像缺组=%d/红外=%d/视频=%d/深度=%d\n",
                tag, r.groups,
                r.anchors.isEmpty() ? "?" : r.anchors.first().toLatin1().constData(),
                r.missing[SessionAligner::Huawei], anchorChanges,
                r.missing[SessionAligner::Sky], r.missing[SessionAligner::Infrared],
                r.missing[SessionAligner::Video], r.missing[SessionAligner::Depth]);
    std::printf("      第 0 组缺路：sky=%d ir=%d video=%d depth=%d huawei=%d\n",
                r.firstMissing[SessionAligner::Sky],
                r.firstMissing[SessionAligner::Infrared],
                r.firstMissing[SessionAligner::Video],
                r.firstMissing[SessionAligner::Depth],
                r.firstMissing[SessionAligner::Huawei]);
}

} // namespace

int main()
{
    const Result control = simulate(false);
    const Result fixed = simulate(true);
    const Result radarSilent = simulate(true, false);
    report("旧行为", control);
    report("雷达优先", fixed);
    report("雷达优先/雷达沉默", radarSilent);

    bool ok = true;
    // 雷达沉默时不能因为等不到锚帧而整段不落盘：宽限期内让位给普通通道
    if (radarSilent.groups <= 0) {
        std::printf("FAIL: 雷达沉默时没有产出一组（应回退到其他通道）\n");
        ok = false;
    }
    if (fixed.anchors.isEmpty() || fixed.anchors.first() != QStringLiteral("huawei")) {
        std::printf("FAIL: 第 0 组锚不是 huawei\n");
        ok = false;
    }
    for (const QString &a : fixed.anchors) {
        if (a != QStringLiteral("huawei")) {
            std::printf("FAIL: 运行中锚变成 %s\n", a.toLatin1().constData());
            ok = false;
            break;
        }
    }
    if (fixed.missing[SessionAligner::Huawei] != 0) {
        std::printf("FAIL: 华为缺 %d 组\n", fixed.missing[SessionAligner::Huawei]);
        ok = false;
    }
    if (fixed.groups != fixed.huaweiFrames) {
        std::printf("FAIL: 组数 %d != 华为帧数 %d\n", fixed.groups, fixed.huaweiFrames);
        ok = false;
    }
    if (fixed.firstMissing[SessionAligner::Sky]
        || fixed.firstMissing[SessionAligner::Infrared]
        || fixed.firstMissing[SessionAligner::Video]
        || fixed.firstMissing[SessionAligner::Depth]) {
        std::printf("FAIL: 第 0 组没有收齐所有通道（启动缓冲窗口没生效）\n");
        ok = false;
    }
    std::printf("%s\n", ok ? "PASS" : "FAIL");
    return ok ? 0 : 1;
}