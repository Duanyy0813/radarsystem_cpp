#include "Iwr6843Radar.h"

#include <QDateTime>
#include <QDebug>
#include <QElapsedTimer>
#include <QFile>
#include <QRegularExpression>
#include <QHostAddress>
#include <QNetworkDatagram>
#include <QSerialPortInfo>
#include <QTextStream>
#include <QTimer>
#include <QUdpSocket>
#include <QtEndian>

#include <algorithm>
#include <cmath>
#include <cstring>

#include "SerialManager.h"
#include "SimpleFft.h"

#ifdef Q_OS_WIN
#include <windows.h>
#endif

namespace
{
// DCA1000 命令帧：5A A5 | cmd(LE16) | len(LE16) | body | AA EE
constexpr quint16 kCmdConnect = 0x0009;
constexpr quint16 kCmdResetFpga = 0x0001;
constexpr quint16 kCmdFpgaGen = 0x0003;
constexpr quint16 kCmdPacketData = 0x000B;
constexpr quint16 kCmdRecordStart = 0x0005;
constexpr quint16 kCmdRecordStop = 0x0006;

// 每个 UDP 包固定 1466 B = 4 B 序号 + 6 B 字节计数 + 1456 B 负载
constexpr int kUdpHeader = 10;

// 字节计数字段（offset 4..9，小端 48 位）= **本包负载之前** FPGA 已发出的 ADC
// 字节总数（DCA1000 用户手册 5.2 / TI E2E 明确确认）。序号只用来数丢了几个包，
// 真正定位帧边界靠它：帧 k 的负载落在 [k*frameBytes, (k+1)*frameBytes)，
// 累计字节计数跨过这个边界时就把包切开。这样从流中间接手（bind 晚于
// RecordStart）也能直接落到帧边界，不需要靠距离谱锐度去猜起点。
inline qint64 packetByteCount(const uchar *p)
{
    qint64 v = 0;
    for (int i = 5; i >= 0; --i) {
        v = (v << 8) | p[4 + i];
    }
    return v;
}

int popCount(quint32 v)
{
    int n = 0;
    while (v) {
        v &= (v - 1);
        ++n;
    }
    return n;
}

// 从一帧原始 ADC 里取第 s 个复采样点（I/Q 各 int16 小端）。
//
// TI 的 8 字节打包是 I0 I1 Q0 Q1 —— 先放两个样本的实部，再放两个虚部，
// 不是常见的 I0 Q0 I1 Q1。按后者解析会让距离谱在 ±Fs/2 出现等幅镜像
// （交接文档 4.3，实测镜像比 0.92），所以这里按组取。
inline void readComplexAt(const char *frame, qint64 sampleIndex, float *re, float *im)
{
    const qint64 groupByte = (sampleIndex >> 1) * 8;
    const int lane = int(sampleIndex & 1) * 2;
    const uchar *p = reinterpret_cast<const uchar *>(frame + groupByte);
    *re = float(qint16(qFromLittleEndian<quint16>(p + lane)));
    *im = float(qint16(qFromLittleEndian<quint16>(p + 4 + lane)));
}

// 交接文档 4.5 的流起点对齐：DCA1000 的字节流起点不一定落在 RX 块边界上，
// 直接按 0 分块会让每个快时间窗混进两段不同 RX 的数据（距离谱出现梳状抬升，
// 锐度从 26892 掉到 5882）。这里对 0…N-1 的每个样本偏移，取 16 个 chirp 块的
// 4 个 RX 做 Hann + N 点 FFT，累加功率后算「峰值/中值」锐度，取锐度最大的偏移。
//
// **偏移必须是偶数**：DCA1000 把两个复采样点打成 8 字节一组（I0 I1 Q0 Q1），
// 组内靠 lane 区分奇偶样本。丢掉奇数个样本（4 字节）会让后面的 I/Q 全部错位
// 读串（I 读到别人的 Q），距离谱直接被抹开 —— 实测会选到 125 这种奇数偏移，
// 亮点偏离 9 个距离单元。丢 2 个样本 = 8 字节，配对关系才保持。
bool computeAlignment(const QByteArray &frame, int numSamples, int numRx,
                      const SimpleFft &fft, int *bestOffset, double *bestSharpness)
{
    if (numSamples <= 0 || !fft.valid() || fft.size() != numSamples) {
        return false;
    }
    constexpr int kBlocks = 16;
    constexpr int kOffsetStep = 2;   // 见上面：按样本对步进
    const qint64 frameSamples = qint64(frame.size()) / 4;

    QVector<double> hann(numSamples);
    for (int i = 0; i < numSamples; ++i) {
        hann[i] = 0.5 - 0.5 * std::cos(2.0 * M_PI * i / double(numSamples));
    }

    QVector<double> sharpness(numSamples, 0.0);
    QVector<double> candidates;      // 只收真实算过的那一半，中位数才有意义
    candidates.reserve(numSamples / kOffsetStep + 1);
    std::vector<std::complex<float>> buf(static_cast<size_t>(numSamples));
    QVector<double> power(numSamples);

    for (int offset = 0; offset < numSamples; offset += kOffsetStep) {
        std::fill(power.begin(), power.end(), 0.0);
        int used = 0;
        for (int b = 0; b < kBlocks; ++b) {
            for (int r = 0; r < numRx; ++r) {
                const qint64 start = qint64(offset) + qint64(b * numRx + r) * numSamples;
                if (start + numSamples > frameSamples) {
                    continue;
                }
                for (int k = 0; k < numSamples; ++k) {
                    float re = 0.0f;
                    float im = 0.0f;
                    readComplexAt(frame.constData(), start + k, &re, &im);
                    buf[size_t(k)] = std::complex<float>(re * float(hann[k]), im * float(hann[k]));
                }
                fft.forward(buf.data());
                for (int k = 0; k < numSamples; ++k) {
                    const double m = double(std::norm(buf[size_t(k)]));
                    power[k] += m;
                }
                ++used;
            }
        }
        if (used == 0) {
            continue;
        }
        double peak = 0.0;
        for (int k = 0; k < numSamples; ++k) {
            peak = std::max(peak, power[k]);
        }
        QVector<double> sorted = power;
        std::nth_element(sorted.begin(), sorted.begin() + numSamples / 2, sorted.end());
        const double median = sorted.at(numSamples / 2);
        sharpness[offset] = median > 0.0 ? peak / median : 0.0;
        candidates.append(sharpness[offset]);
    }

    int best = 0;
    for (int i = kOffsetStep; i < numSamples; i += kOffsetStep) {
        if (sharpness[i] > sharpness[best]) {
            best = i;
        }
    }
    QVector<double> all = candidates;
    std::nth_element(all.begin(), all.begin() + all.size() / 2, all.end());
    const double medianSharp = all.at(all.size() / 2);
    const double bestSharp = sharpness[best];

    *bestOffset = best;
    *bestSharpness = bestSharp;
    // 数据流退化时（锐度不足候选里位数的 1.5 倍）本帧不锁定，下一帧重试
    return bestSharp > 1.5 * medianSharp && bestSharp > 0.0;
}
} // namespace

// ---------------------------------------------------------------------------
// 参数
// ---------------------------------------------------------------------------
QString Iwr6843Params::describe() const
{
    return QStringLiteral("IWR6843: %1 GHz · %2 采样 × %3 脉冲 × %4RX × %5TX · "
                          "%6 GHz 带宽 · ΔR %7 m · %8 Hz · %9 MB/s")
        .arg(startFreqGHz, 0, 'f', 1)
        .arg(numAdcSamples)
        .arg(numLoops)
        .arg(numRx)
        .arg(numTx)
        .arg(bandwidthGHz(), 0, 'f', 2)
        .arg(rangeResolutionM(), 0, 'f', 2)
        .arg(1000.0 / framePeriodMs, 0, 'f', 1)
        .arg(dataRateMBps(), 0, 'f', 2);
}

QJsonObject Iwr6843Params::toJson() const
{
    QJsonObject o;
    o["chip"] = QStringLiteral("IWR6843 ES2.0 + DCA1000EVM");
    o["numAdcSamples"] = numAdcSamples;
    o["numLoops"] = numLoops;
    o["numRx"] = numRx;
    o["numTx"] = numTx;
    o["chirpsPerFrame"] = chirpsPerFrame();
    o["frameBytes"] = double(frameBytes());
    o["startFreqGHz"] = startFreqGHz;
    o["slopeMHzPerUs"] = slopeMHzPerUs;
    o["adcRateKsps"] = adcRateKsps;
    o["idleTimeUs"] = idleTimeUs;
    o["rampEndUs"] = rampEndUs;
    o["framePeriodMs"] = framePeriodMs;
    o["bandwidthGHz"] = bandwidthGHz();
    o["rangeResolutionM"] = rangeResolutionM();
    o["maxRangeM"] = maxRangeM();
    o["velocityResolutionMps"] = velocityResolutionMps();
    o["rdVelocityBins"] = rdVelocityBins();
    o["rdVelocityResolutionMps"] = rdVelocityResolutionMps();
    o["maxVelocityMps"] = maxVelocityMps();
    o["dataRateMBps"] = dataRateMBps();
    o["configPath"] = configPath;
    o["configText"] = configText;
    o["rawLayout"] = QStringLiteral(
        "每复采样点 4 B（I/Q 各 int16 小端），8 B 一组 = I0 I1 Q0 Q1；"
        "样本排列 chirp -> RX -> sample；硬件 Q 符号相反，做距离谱时虚部需取反");
    return o;
}

bool parseIwr6843Config(const QString &path, Iwr6843Params *out, QString *error)
{
    QFile f(path);
    if (!f.open(QIODevice::ReadOnly | QIODevice::Text)) {
        if (error) {
            *error = QStringLiteral("打不开配置文件：%1").arg(path);
        }
        return false;
    }
    const QString text = QString::fromUtf8(f.readAll());
    f.close();

    Iwr6843Params p;
    p.configText = text;
    p.configPath = path;

    bool sawProfile = false;
    bool sawFrame = false;
    bool sawChannel = false;
    int chirpLines = 0;
    int maxChirpIdx = -1;
    int lineNo = 0;

    const QStringList lines = text.split(QLatin1Char('\n'));
    for (const QString &rawLine : lines) {
        ++lineNo;
        const QString line = rawLine.trimmed();
        if (line.isEmpty() || line.startsWith(QLatin1Char('%'))
            || line.startsWith(QLatin1Char('#'))) {
            continue;
        }
        const QStringList t = line.split(QRegularExpression(QStringLiteral("\\s+")),
                                         Qt::SkipEmptyParts);
        if (t.isEmpty()) {
            continue;
        }
        auto field = [&t](int idx) -> double {
            return idx < t.size() ? t.at(idx).toDouble() : 0.0;
        };

        if (t.at(0) == QLatin1String("profileCfg")) {
            if (t.size() < 12) {
                if (error) {
                    *error = QStringLiteral("第 %1 行 profileCfg 字段不足 12 个").arg(lineNo);
                }
                return false;
            }
            p.startFreqGHz = field(2);
            p.idleTimeUs = field(3);
            p.adcStartTimeUs = field(4);
            p.rampEndUs = field(5);
            p.slopeMHzPerUs = field(8);
            p.numAdcSamples = int(field(10));
            p.adcRateKsps = field(11);
            sawProfile = true;
        } else if (t.at(0) == QLatin1String("frameCfg")) {
            if (t.size() < 6) {
                if (error) {
                    *error = QStringLiteral("第 %1 行 frameCfg 字段不足 6 个").arg(lineNo);
                }
                return false;
            }
            p.numLoops = int(field(3));
            p.framePeriodMs = field(5);
            sawFrame = true;
        } else if (t.at(0) == QLatin1String("channelCfg")) {
            if (t.size() < 3) {
                if (error) {
                    *error = QStringLiteral("第 %1 行 channelCfg 字段不足").arg(lineNo);
                }
                return false;
            }
            p.numRx = popCount(quint32(t.at(1).toUInt(nullptr, 0)));
            p.numTx = popCount(quint32(t.at(2).toUInt(nullptr, 0)));
            sawChannel = true;
        } else if (t.at(0) == QLatin1String("chirpCfg")) {
            ++chirpLines;
            if (t.size() >= 2) {
                maxChirpIdx = std::max(maxChirpIdx, t.at(1).toInt());
            }
        } else if (t.at(0) == QLatin1String("adcCfg")) {
            // adcCfg 2 1 = 16 bit、复数(1x)；本程序按 16 bit 复数解包
            if (t.size() >= 2 && t.at(1).toInt() != 2) {
                if (error) {
                    *error = QStringLiteral("第 %1 行 adcCfg 不是 16 bit（当前 %2），"
                                            "本程序按 16 bit 复数解包")
                                 .arg(lineNo)
                                 .arg(t.at(1));
                }
                return false;
            }
        }
    }

    if (!sawProfile || !sawFrame || !sawChannel) {
        if (error) {
            *error = QStringLiteral("配置缺少 profileCfg / frameCfg / channelCfg 之一");
        }
        return false;
    }
    // chirpCfg 的数量应当等于使能的 TX 数；不一致说明配置文件被改坏了
    if (chirpLines > 0 && maxChirpIdx + 1 != p.numTx) {
        if (error) {
            *error = QStringLiteral("chirpCfg 覆盖 %1 个 chirp，但 channelCfg 使能了 %2 个 TX")
                         .arg(maxChirpIdx + 1)
                         .arg(p.numTx);
        }
        return false;
    }
    if (p.numAdcSamples <= 0 || (p.numAdcSamples & (p.numAdcSamples - 1)) != 0) {
        if (error) {
            *error = QStringLiteral("采样点数 %1 不是 2 的幂，radix-2 FFT 无法处理")
                         .arg(p.numAdcSamples);
        }
        return false;
    }
    if (p.numLoops <= 0 || (p.numLoops & (p.numLoops - 1)) != 0) {
        if (error) {
            *error = QStringLiteral("慢时间脉冲数 %1 不是 2 的幂").arg(p.numLoops);
        }
        return false;
    }
    if (p.numRx <= 0 || p.numTx <= 0 || p.framePeriodMs <= 0.0) {
        if (error) {
            *error = QStringLiteral("numRx/numTx/帧周期不合法");
        }
        return false;
    }
    if (p.frameBytes() <= 0 || p.frameBytes() > 8 * 1024 * 1024) {
        if (error) {
            *error = QStringLiteral("每帧 %1 字节超出合理范围（1 B ~ 8 MB）").arg(p.frameBytes());
        }
        return false;
    }

    *out = p;
    return true;
}

// ---------------------------------------------------------------------------
// UDP 接收线程
// ---------------------------------------------------------------------------
Iwr6843UdpReceiver::Iwr6843UdpReceiver(QObject *parent)
    : QObject(parent)
{
}

void Iwr6843UdpReceiver::run(const QString &bindIp, int port, qint64 frameBytes,
                             int numSamples, int numRx, const QString &allowedSourceIp)
{
    stop_.store(false, std::memory_order_relaxed);

    // 真机模式只允许 DCA1000（192.168.33.180）发包。否则残留的 fake_dca.py
    // 或任何本机进程都能往 4098 灌合成 ADC，和真实流一起参与序号/字节计数，
    // 最终在 RD 上混出一个看似"运动目标"的亮点。只听模式下留空，合成/回放
    // 工具从本机 192.168.33.30 发包仍要走同一条链路。
    // 源地址比较用 32 位 IPv4 整数，不在每个包上转 QString。DCA 是 20 Hz ×
    // 270 包/s，笔记本上每秒 5400 次字符串分配 + IPv6 映射判断会明显放大卡顿。
    const QHostAddress allowedAddr(allowedSourceIp);
    const bool filterSource = !allowedSourceIp.isEmpty() && !allowedAddr.isNull()
                              && allowedAddr.toIPv4Address() != 0;
    const quint32 allowedV4 = filterSource ? allowedAddr.toIPv4Address() : 0;
    qint64 foreignPackets = 0;

    QUdpSocket sock;
    // 7.9 MB/s ≈ 5400 包/s 的突发很容易把默认 64 KB 缓冲打满。必须在 bind
    // 之前申请：Windows 下 bind 之后再改 SO_RCVBUF 对新会话不一定生效。
    // 这里只是"要"，Windows 会在策略上限处静默截断，所以再把实际值读回来
    // 放进状态栏，换机后不用猜是不是被系统限到了几十 KB。
    constexpr int kRecvBufferBytes = 16 * 1024 * 1024;
    sock.setSocketOption(QAbstractSocket::ReceiveBufferSizeSocketOption, kRecvBufferBytes);
    if (!sock.bind(QHostAddress(bindIp), quint16(port),
                   QUdpSocket::ShareAddress | QUdpSocket::ReuseAddressHint)) {
        emit errorOccurred(QStringLiteral("绑定 %1:%2 失败：%3")
                               .arg(bindIp)
                               .arg(port)
                               .arg(sock.errorString()));
        emit finished();
        return;
    }
    // Qt 在 Windows 上是延迟创建 SOCKET 的：bind 前 setSocketOption 只记在
    // 待应用表里，真正 bind 时未必落到原生 socket 上。bind 后再设一次并读回，
    // 确保拿到的是内核实际缓冲（原生 Winsock 可以稳定设到 16 MB）。
    sock.setSocketOption(QAbstractSocket::ReceiveBufferSizeSocketOption, kRecvBufferBytes);
    const qint64 recvBufferBytes =
        sock.socketOption(QAbstractSocket::ReceiveBufferSizeSocketOption).toLongLong();
    qWarning().noquote() << QStringLiteral("[IWR UDP] 收缓冲申请 %1 MB，系统实际 %2 MB")
                                .arg(double(kRecvBufferBytes) / (1024.0 * 1024.0), 0, 'f', 1)
                                .arg(double(recvBufferBytes) / (1024.0 * 1024.0), 0, 'f', 1);

    SimpleFft fft(numSamples);

    // buf 始终从某个帧边界开始：只有凑够完整 frameBytes 才切出一帧。
    // 字节计数可用时，帧边界由累计字节数直接给出（确定性，不靠猜）。
    QByteArray buf;
    buf.reserve(int(std::min<qint64>(frameBytes * 2, 4 * 1024 * 1024)));

    qint64 expectedSeq = -1;
    qint64 frames = 0;
    qint64 packets = 0;
    qint64 lost = 0;
    qint64 gapFrames = 0;   // 补过零的坏帧（丢包被填平）——落盘能查、RD 不出图
    qint64 bytes = 0;
    qint64 winStart = QDateTime::currentMSecsSinceEpoch();
    qint64 winFrames = 0;
    qint64 winBytes = 0;
    int packetsInFrame = 0;

    // 按累计字节数组帧的核心状态：
    //   expectedByte = 下一包负载应该出现的流绝对位置（本包字节计数应等于它）
    //   buf 里已收的字节数 = expectedByte - frameStartByte
    //   firstByteCount 用于判断字节计数字段是否有效（老工具全写 0）
    qint64 expectedByte = -1;
    qint64 frameStartByte = -1;
    bool byteCountValid = false;
    bool probeDone = false;    // 探测只做一次，失败就永久退回锐度
    int byteCountProbe = 0;

    bool alignedOk = false;
    int dropBytes = 0;
    int alignAttempts = 0;
    // 当前这一帧组装过程中是否补过零：补过零的帧相位不连续，算出来的 RD 是错的
    bool gapFilledInFrame = false;

    QByteArray dgram;
    dgram.resize(2048);

    while (!stop_.load(std::memory_order_relaxed)) {
        if (!sock.waitForReadyRead(20)) {
            // 超时也要走一遍统计窗口，否则没有数据时界面完全不刷新
        } else {
            int budget = 1024; // 一轮最多排空 1024 个包，避免统计窗口被饿死
            while (budget-- > 0 && sock.hasPendingDatagrams()) {
                QHostAddress sender;
                const qint64 n = sock.readDatagram(dgram.data(), dgram.size(), &sender);
                if (n <= kUdpHeader) {
                    continue;
                }
                if (filterSource) {
                    // 只比 IPv4 整数。Qt 在 IPv4 socket 上给的就是 IPv4 地址；
                    // 即便是 ::ffff:a.b.c.d 映射形式，toIPv4Address() 也能还原。
                    if (sender.toIPv4Address() != allowedV4) {
                        // 不更新 packets/lost/expectedByte：外来流必须对这个
                        // 收包器完全不可见，否则一样会把真实帧的字节位置带偏。
                        ++foreignPackets;
                        continue;
                    }
                }
                const uchar *p = reinterpret_cast<const uchar *>(dgram.constData());
                const quint32 seq = qFromLittleEndian<quint32>(p);
                const qint64 byteCount = packetByteCount(p);
                const int payload = int(n) - kUdpHeader;

                ++packets;
                bytes += payload;
                winBytes += payload;

                if (expectedSeq < 0) {
                    expectedSeq = seq;
                }
                if (seq > expectedSeq) {
                    lost += qint64(seq) - expectedSeq;
                    expectedSeq = seq;
                } else if (seq < quint32(expectedSeq)) {
                    continue; // 重复包（DCA 重传/网卡重复），丢弃
                }
                expectedSeq = qint64(seq) + 1;

                // 探测字节计数是否可信：首包拿它的计数作流基准，之后每包的
                // 计数必须等于「基准 + 前面各包负载之和」。老工具全写 0，
                // 第二包就对不上 —— 探测一次即判定失败，永久退回锐度，
                // 且绝不 clear buf（否则锐度路径永远凑不齐一帧）。
                if (!probeDone && byteCountProbe < 4) {
                    if (expectedByte < 0) {
                        expectedByte = byteCount;
                        frameStartByte = byteCount;
                        byteCountProbe = 1;
                    } else if (byteCount == expectedByte) {
                        ++byteCountProbe;
                    } else {
                        probeDone = true;      // 判定失败，不再重置
                        byteCountValid = false;
                    }
                    if (byteCountProbe >= 3) {
                        byteCountValid = true;
                        probeDone = true;
                        emit aligned(0, 0.0); // 按头部计数锁定，无需丢样本
                    }
                }
                if (!probeDone && byteCountProbe >= 4) {
                    probeDone = true;          // 兜底：探测超时按失败处理
                    byteCountValid = false;
                }

                // 把本包负载粘到流的正确位置。
                // 用 appendData/appendLen 收敛三条分支（正常 / 缺口补零 / 重叠裁剪）。
                const char *appendData = dgram.constData() + kUdpHeader;
                int appendLen = payload;

                if (byteCountValid) {
                    if (byteCount > expectedByte) {
                        // 缺口：按字节数补零（比按包数精确，末包不足 1456 也对）
                        const qint64 gap = byteCount - expectedByte;
                        if (gap > frameBytes) {
                            // 缺口超过一帧 = 断流重来，从本包字节计数重新开始
                            buf.clear();
                            frameStartByte = byteCount;
                            packetsInFrame = 0;
                            gapFilledInFrame = false;
                        } else {
                            buf.append(QByteArray(int(gap), '\0'));
                            gapFilledInFrame = true;
                        }
                        expectedByte = byteCount;
                    } else if (byteCount < expectedByte) {
                        // 字节计数回退：重复/乱序到已收区间，按重叠裁掉
                        const qint64 overlap = expectedByte - byteCount;
                        if (overlap >= payload) {
                            continue;
                        }
                        appendData += overlap;
                        appendLen -= int(overlap);
                    }
                }
                buf.append(appendData, appendLen);
                expectedByte += appendLen;
                ++packetsInFrame;

                // 字节计数可用时，buf 起点就是帧边界：若起始落在帧中间
                // （bind 晚），先丢掉不足一帧的前缀，从整帧处开始切。
                if (byteCountValid && frameStartByte >= 0
                    && frameStartByte % frameBytes != 0) {
                    const int trim = int(frameBytes - frameStartByte % frameBytes);
                    if (buf.size() < trim) {
                        continue;
                    }
                    buf.remove(0, trim);
                    frameStartByte += trim;
                    packetsInFrame = 0;
                }

                while (buf.size() >= frameBytes) {
                    if (!byteCountValid && !alignedOk) {
                        int off = 0;
                        double sharp = 0.0;
                        ++alignAttempts;
                        if (computeAlignment(buf.left(int(frameBytes)), numSamples, numRx,
                                             fft, &off, &sharp)) {
                            alignedOk = true;
                            dropBytes = off * 4;
                            emit aligned(off, sharp);
                        } else {
                            if (alignAttempts >= 10) {
                                alignedOk = true;
                                dropBytes = 0;
                                emit aligned(-1, sharp);
                            } else {
                                buf.remove(0, int(frameBytes));
                                packetsInFrame = 0;
                                continue;
                            }
                        }
                        if (dropBytes > 0) {
                            const int d = int(std::min<qint64>(dropBytes, buf.size()));
                            buf.remove(0, d);
                            dropBytes -= d;
                            frameStartByte += d;
                        }
                        continue;
                    }
                    const QByteArray frame = buf.left(int(frameBytes));
                    buf.remove(0, int(frameBytes));
                    frameStartByte += frameBytes;
                    ++frames;
                    ++winFrames;
                    const int inFrame = packetsInFrame;
                    packetsInFrame = 0;
                    const bool gapFlag = gapFilledInFrame;
                    gapFilledInFrame = false;
                    if (gapFlag) {
                        ++gapFrames;
                    }
                    emit frameReady(frame, QDateTime::currentMSecsSinceEpoch(), inFrame, gapFlag);
                }
            }
        }

        const qint64 now = QDateTime::currentMSecsSinceEpoch();
        const qint64 span = now - winStart;
        if (span >= 1000) {
            const double fps = double(winFrames) * 1000.0 / double(span);
            const double mbps = double(winBytes) / (double(span) / 1000.0) / 1e6;
            emit statsChanged(frames, packets, lost, bytes, fps, mbps, gapFrames,
                              foreignPackets, recvBufferBytes);
            winStart = now;
            winFrames = 0;
            winBytes = 0;
        }
    }

    emit statsChanged(frames, packets, lost, bytes, 0.0, 0.0, gapFrames,
                      foreignPackets, recvBufferBytes);
    emit finished();
}

// ---------------------------------------------------------------------------
// 控制器
// ---------------------------------------------------------------------------
Iwr6843Radar::Iwr6843Radar(QObject *parent)
    : QObject(parent)
{
    serial_ = new SerialManager();
    serial_->moveToThread(&serialThread_);
    connect(&serialThread_, &QThread::finished, serial_, &QObject::deleteLater);
    connect(serial_, &SerialManager::dataReceived, this, &Iwr6843Radar::onCliData,
            Qt::QueuedConnection);
    connect(serial_, &SerialManager::serialError, this, &Iwr6843Radar::onSerialError,
            Qt::QueuedConnection);
    serialThread_.setObjectName(QStringLiteral("iwr6843-cli"));
    serialThread_.start();

    receiver_ = new Iwr6843UdpReceiver();
    receiver_->moveToThread(&udpThread_);
    connect(&udpThread_, &QThread::finished, receiver_, &QObject::deleteLater);
    connect(receiver_, &Iwr6843UdpReceiver::frameReady, this,
            &Iwr6843Radar::onReceiverFrame, Qt::QueuedConnection);
    connect(receiver_, &Iwr6843UdpReceiver::statsChanged, this,
            &Iwr6843Radar::onReceiverStats, Qt::QueuedConnection);
    connect(receiver_, &Iwr6843UdpReceiver::aligned, this, &Iwr6843Radar::onAligned,
            Qt::QueuedConnection);
    connect(receiver_, &Iwr6843UdpReceiver::errorOccurred, this,
            &Iwr6843Radar::errorOccurred, Qt::QueuedConnection);
    udpThread_.setObjectName(QStringLiteral("iwr6843-udp"));
    // 收包线程抬到高优先级：20 Hz × 270 包 = 每秒 5400 次 readDatagram，一旦被
    // 视频缩放/写盘抢占，socket 缓冲会在几十毫秒内被 DCA 打满，表现出来就是
    // 「丢包 → 补零 → RD 跳变」。线程里只做 memcpy 与组帧，优先级抬高不会饿死界面。
    udpThread_.start(QThread::HighPriority);

    stepTimer_ = new QTimer(this);
    stepTimer_->setInterval(kLineGapMs);
    connect(stepTimer_, &QTimer::timeout, this, &Iwr6843Radar::onTimerStep);
}

Iwr6843Radar::~Iwr6843Radar()
{
    disconnect(this, nullptr, nullptr, nullptr);
    stop();
    if (cliOpened_ && serial_ && serial_->isOpen()) {
        serial_->close();
        cliOpened_ = false;
    }
    serialThread_.quit();
    if (!serialThread_.wait(3000)) {
        serialThread_.terminate();
        serialThread_.wait(1000);
    }
    udpThread_.quit();
    if (!udpThread_.wait(3000)) {
        // 运行中的 QThread 析构会 abort 进程；退出路径上最后兜底强制终止
        udpThread_.terminate();
        udpThread_.wait(1000);
    }
}

namespace
{
#ifdef Q_OS_WIN
// XDS110 在设备树里是两个复合接口：MI_00 = Application/User UART（mmwDemo CLI），
// MI_03 = Auxiliary Data Port。两者 VID/PID 完全相同，Windows 给的友好名也都是
// 「USB 串行设备 (COMx)」，只能从设备实例的 PortName 反查。
//
// 为什么不"打开端口试提示符"：交接文档第 7 节明确写了 XDS110 的 CDC 一旦被
// 反复开关就可能卡死（只能雷达断电恢复），配置前先探测一次风险不值得。
QString portNameForInterface(const char *miSuffix)
{
    const QString base = QStringLiteral("SYSTEM\\CurrentControlSet\\Enum\\USB"
                                        "\\VID_0451&PID_BEF3&") + QLatin1String(miSuffix);
    HKEY key = nullptr;
    if (RegOpenKeyExW(HKEY_LOCAL_MACHINE, reinterpret_cast<LPCWSTR>(base.utf16()), 0,
                      KEY_READ, &key) != ERROR_SUCCESS) {
        return QString();
    }
    QString found;
    DWORD idx = 0;
    wchar_t subName[256];
    while (found.isEmpty()) {
        DWORD len = 256;
        if (RegEnumKeyExW(key, idx++, subName, &len, nullptr, nullptr, nullptr, nullptr)
            != ERROR_SUCCESS) {
            break;
        }
        const QString sub = base + QLatin1Char('\\') + QString::fromWCharArray(subName, int(len))
                            + QStringLiteral("\\Device Parameters");
        HKEY params = nullptr;
        if (RegOpenKeyExW(HKEY_LOCAL_MACHINE, reinterpret_cast<LPCWSTR>(sub.utf16()), 0,
                          KEY_READ, &params) != ERROR_SUCCESS) {
            continue;
        }
        wchar_t portName[64];
        DWORD size = sizeof(portName);
        DWORD type = 0;
        if (RegQueryValueExW(params, L"PortName", nullptr, &type,
                             reinterpret_cast<LPBYTE>(portName), &size) == ERROR_SUCCESS
            && type == REG_SZ) {
            found = QString::fromWCharArray(portName);
        }
        RegCloseKey(params);
    }
    RegCloseKey(key);
    return found.trimmed();
}
#endif
} // namespace

QStringList Iwr6843Radar::listCliPorts()
{
#ifdef Q_OS_WIN
    // 设备实例里的 MI_00 才是 CLI 口；拿到就直接定死，不再让用户猜 COM12/COM13
    const QString cli = portNameForInterface("MI_00");
    const QString aux = portNameForInterface("MI_03");
    if (!cli.isEmpty()) {
        return QStringList{cli};
    }
    if (!aux.isEmpty()) {
        // 只会拿到 MI_03（例如没插到 MI_00）时至少把它列出来，后面靠提示符超时兜底
        return QStringList{aux};
    }
#endif
    QStringList cliPorts;
    const auto ports = QSerialPortInfo::availablePorts();
    for (const QSerialPortInfo &info : ports) {
        if (info.hasVendorIdentifier() && info.hasProductIdentifier()
            && info.vendorIdentifier() == 0x0451 && info.productIdentifier() == 0xBEF3) {
            cliPorts.append(info.portName());
        }
    }
    cliPorts.sort();
    return cliPorts;
}

QString Iwr6843Radar::findCliPort()
{
    const QStringList list = listCliPorts();
    return list.isEmpty() ? QString() : list.first();
}

bool Iwr6843Radar::start(const QString &port, const QString &configPath,
                         const QString &bindIp, QString *error)
{
    if (running_) {
        teardown(QStringLiteral("重新启动"));
    }
    Iwr6843Params params;
    QString err;
    if (!parseIwr6843Config(configPath, &params, &err)) {
        if (error) {
            *error = err;
        }
        return false;
    }
    params_ = params;
    bindIp_ = bindIp;

    configLines_.clear();
    const QStringList lines = params_.configText.split(QLatin1Char('\n'));
    for (const QString &rawLine : lines) {
        const QString line = rawLine.trimmed();
        if (line.isEmpty() || line.startsWith(QLatin1Char('%'))
            || line.startsWith(QLatin1Char('#'))) {
            continue;
        }
        configLines_.append(line);
    }
    if (configLines_.isEmpty()) {
        if (error) {
            *error = QStringLiteral("配置文件里没有可下发的命令行");
        }
        return false;
    }

    {
        QString openErr;
        if (!serial_->open(port, 115200, &openErr)) {
            if (error) {
                *error = QStringLiteral("打开 %1 失败：%2").arg(port, openErr);
            }
            return false;
        }
    }
    cliOpened_ = true;
    serial_->setLowLatency(true); // 配置阶段逐行等提示符，聚合延迟会乘以行数
    serial_->clearInputBuffer();

    if (!control_) {
        control_ = new QUdpSocket(this);
    }
    if (!control_->bind(QHostAddress(bindIp_), quint16(controlPort_),
                        QUdpSocket::ShareAddress | QUdpSocket::ReuseAddressHint)) {
        const QString bindErr = control_->errorString();
        serial_->close();
        if (error) {
            *error = QStringLiteral("绑定 %1:%2 失败：%3")
                         .arg(bindIp_)
                         .arg(controlPort_)
                         .arg(bindErr);
        }
        return false;
    }

    stats_ = Iwr6843Stats();
    failReported_ = false;
    configIdx_ = 0;
    dcaIdx_ = 0;
    cliPending_.clear();
    promptSeen_ = false;
    anyCliBytes_ = false;
    running_ = true;
    startedAtMs_ = QDateTime::currentMSecsSinceEpoch();
    stage_ = Stage::CliConfig;

    emit stateChanged(true);
    emit info(QStringLiteral("[IWR6843] %1").arg(params_.describe()));
    emit info(QStringLiteral("[IWR6843] CLI %1 @115200，配置 %2（%3 行），"
                             "DCA %4:4096 → 数据 %5:%6")
                  .arg(port, configPath)
                  .arg(configLines_.size())
                  .arg(dcaIp_)
                  .arg(bindIp_)
                  .arg(dataPort_));
    sendNextConfigLine();
    stepTimer_->start();
    return true;
}

bool Iwr6843Radar::startListenOnly(const QString &configPath, const QString &bindIp,
                                  QString *error)
{
    if (running_) {
        teardown(QStringLiteral("重新启动"));
    }
    Iwr6843Params params;
    QString err;
    if (!parseIwr6843Config(configPath, &params, &err)) {
        if (error) {
            *error = err;
        }
        return false;
    }
    params_ = params;
    bindIp_ = bindIp;
    stats_ = Iwr6843Stats();
    failReported_ = false;
    running_ = true;
    stage_ = Stage::Streaming;
    startedAtMs_ = QDateTime::currentMSecsSinceEpoch();

    emit stateChanged(true);
    emit info(QStringLiteral("[IWR6843] 只听模式（不配置雷达、不发 DCA 命令）：%1").arg(params_.describe()));
    if (!udpThread_.isRunning()) {
        udpThread_.start();
    }
    // 只听模式：fake_dca.py / replay_dca.py 从本机 192.168.33.30 发包，
    // 不限制源地址，否则合成/回放回归全部失效。
    const QString allowedSource;
    QMetaObject::invokeMethod(receiver_, "run", Qt::QueuedConnection,
                              Q_ARG(QString, bindIp_), Q_ARG(int, dataPort_),
                              Q_ARG(qint64, params_.frameBytes()),
                              Q_ARG(int, params_.numAdcSamples),
                              Q_ARG(int, params_.numRx),
                              Q_ARG(QString, allowedSource));
    return true;
}

void Iwr6843Radar::stop()
{
    if (!running_ && stage_ == Stage::Idle) {
        return;
    }
    teardown(QStringLiteral("停止"));
}

void Iwr6843Radar::teardown(const QString &reason)
{
    stepTimer_->stop();
    const bool wasStreaming = (stage_ == Stage::Streaming);

    if (wasStreaming) {
        // 先停 DCA 再停雷达：反过来的话 DCA 还在把残余数据往网上打
        sendRecordStop();
        receiver_->requestStop();
        udpThread_.quit();
        // 收包循环每 20 ms 检查一次停止标志，正常一个周期就退出；
        // 保留 500 ms 兜底，避免 UI 线程在「停止推流」上干等最多 3 秒。
        // 超时也不会 UAF：接收器由 QThread::finished 的 deleteLater 回收。
        udpThread_.wait(500);
    }
    // 关键：**不要关 CLI 串口**。交接文档第 7 节写明 XDS110 的 CDC 在运行中
    // 关闭/重开后可能直接卡死，只有雷达断电才能恢复（今天就踩到一次：
    // 配完一轮后把口关掉，下一次运行连 "mmwDemo:/>" 都收不到了）。
    // 所以整个会话只打开一次，只有进程退出时才关。
    if (serial_ && serial_->isOpen() && wasStreaming) {
        serial_->sendLine(QStringLiteral("sensorStop"));
    }
    if (control_) {
        control_->close();
    }
    stage_ = Stage::Idle;
    if (running_) {
        running_ = false;
        emit stateChanged(false);
        emit info(QStringLiteral("[IWR6843] 已停止（%1）：帧 %2，包 %3，丢包 %4（%5%），"
                                 "累计 %6 MB")
                      .arg(reason)
                      .arg(stats_.frames)
                      .arg(stats_.packets)
                      .arg(stats_.lost)
                      .arg(stats_.packets + stats_.lost > 0
                               ? 100.0 * double(stats_.lost)
                                     / double(stats_.packets + stats_.lost)
                               : 0.0,
                           0,
                           'f', 2)
                      .arg(double(stats_.bytes) / 1e6, 0, 'f', 1));
    }
}

void Iwr6843Radar::sendRecordStop()
{
    // RECORD_STOP 必须在 socket 关闭前发出去，否则 DCA 会一直处于"记录中"
    if (control_ && control_->state() == QAbstractSocket::BoundState) {
        const QByteArray cmd = dcaCommand(kCmdRecordStop, QByteArray());
        control_->writeDatagram(cmd, QHostAddress(dcaIp_), quint16(controlPort_));
        control_->flush();
    }
}

QByteArray Iwr6843Radar::dcaCommand(quint16 cmd, const QByteArray &body) const
{
    QByteArray out;
    out.append(char(0x5A));
    out.append(char(0xA5));
    out.append(char(cmd & 0xFF));
    out.append(char((cmd >> 8) & 0xFF));
    out.append(char(body.size() & 0xFF));
    out.append(char((body.size() >> 8) & 0xFF));
    out.append(body);
    out.append(char(0xAA));
    out.append(char(0xEE));
    return out;
}

void Iwr6843Radar::onTimerStep()
{
    const qint64 now = QDateTime::currentMSecsSinceEpoch();
    if (stage_ == Stage::CliConfig) {
        if (now - lineSentAtMs_ < kLineGapMs) {
            return;
        }
        if (!promptSeen_ && now - lineSentAtMs_ < kPromptTimeoutMs) {
            return;
        }
        sendNextConfigLine();
    } else if (stage_ == Stage::DcaInit) {
        if (now - dcaSentAtMs_ < kDcaGapMs) {
            return;
        }
        sendNextDcaCommand();
    }
}

void Iwr6843Radar::sendNextConfigLine()
{
    if (!running_) {
        return;
    }
    if (configIdx_ >= configLines_.size()) {
        // 全部发完：等最后一条（sensorStart）的提示符，再进 DCA 初始化
        if (!promptSeen_ && QDateTime::currentMSecsSinceEpoch() - lineSentAtMs_ < kPromptTimeoutMs) {
            return;
        }
        const bool isSensorStart = !configLines_.isEmpty()
                                   && configLines_.last().startsWith(QLatin1String("sensorStart"));
        if (isSensorStart && !lastLineDone_) {
            emit errorOccurred(QStringLiteral(
                "[IWR6843] sensorStart 没有回 Done：雷达没有真正启动，DCA1000 收不到 LVDS 数据。"
                "按交接文档第 7 节，先看是否有 Init Calibration Status = 0x1ffe"
                "（每帧数据率超限）——本次配置 %1 字节/帧、%2 MB/s；"
                "若确认参数没问题，需要给雷达断电复位后重试。")
                                   .arg(params_.frameBytes())
                                   .arg(params_.dataRateMBps(), 0, 'f', 1));
        }
        emit info(QStringLiteral("[IWR6843] 配置下发完成，初始化 DCA1000…"));
        stage_ = Stage::DcaInit;
        dcaQueue_ = {
            dcaCommand(kCmdConnect, QByteArray()),
            dcaCommand(kCmdResetFpga, QByteArray()),
            dcaCommand(kCmdFpgaGen, QByteArray::fromHex("01020102031e")),
            dcaCommand(kCmdPacketData, QByteArray::fromHex("c005350c0000")),
            dcaCommand(kCmdRecordStart, QByteArray()),
        };
        dcaCodes_ = {kCmdConnect, kCmdResetFpga, kCmdFpgaGen, kCmdPacketData, kCmdRecordStart};
        dcaIdx_ = 0;
        dcaSentAtMs_ = 0;
        sendNextDcaCommand();
        return;
    }

    // 发了三条还一个字都没回来：多半选到了 MI_03（辅助数据口）或端口根本没通，
    // 与其把剩下的 28 条各等 500 ms 超时，不如立刻报出来
    if (configIdx_ >= 3 && !anyCliBytes_) {
        emit errorOccurred(QStringLiteral(
            "[IWR6843] 连发 3 条命令没有任何回应：当前端口不是 mmwDemo CLI 口"
            "（要 XDS110 的 Application/User UART，即设备实例里的 MI_00），"
            "或雷达板没上电/固件没跑起来。已停止。"));
        teardown(QStringLiteral("CLI 无回应"));
        return;
    }
    if (configIdx_ > 0) {
        emit info(QStringLiteral("[IWR6843 CLI] #%1 %2")
                      .arg(configIdx_)
                      .arg(promptSeen_ ? QStringLiteral("OK")
                                       : QStringLiteral("超时（未收到 mmwDemo:/>）")));
    }
    lastLineDone_ = false;
    const QString line = configLines_.at(configIdx_++);
    QString err;
    if (!serial_->sendLine(line, &err)) {
        emit errorOccurred(QStringLiteral("下发「%1」失败：%2").arg(line, err));
        teardown(QStringLiteral("串口写失败"));
        return;
    }
    promptSeen_ = false;
    lineSentAtMs_ = QDateTime::currentMSecsSinceEpoch();
    cliPending_.clear();
}

void Iwr6843Radar::sendNextDcaCommand()
{
    if (!running_) {
        return;
    }
    if (dcaIdx_ >= dcaQueue_.size()) {
        finishStartup();
        return;
    }
    // 先看上一条有没有 ACK：DCA 对每条命令都会回一帧「同码 + len=0」。
    // 原工程不校验，所以"FPGA configuration completed"这类日志并不代表 DCA 真的应答；
    // 这里校验一次，之后收不到数据时能立刻分清是 DCA 没配好还是雷达没推流。
    if (dcaIdx_ > 0) {
        const quint16 prev = dcaIdx_ <= dcaCodes_.size() ? dcaCodes_.at(dcaIdx_ - 1) : 0;
        const bool acked = checkDcaAck(prev);
        emit info(QStringLiteral("[IWR6843] DCA 命令 0x%1 %2")
                      .arg(prev, 4, 16, QLatin1Char('0'))
                      .arg(acked ? QStringLiteral("ACK") : QStringLiteral("无回应（继续）")));
    }
    const QByteArray &cmd = dcaQueue_.at(dcaIdx_++);
    if (control_) {
        control_->writeDatagram(cmd, QHostAddress(dcaIp_), quint16(controlPort_));
        control_->flush();
    }
    dcaSentAtMs_ = QDateTime::currentMSecsSinceEpoch();
}

bool Iwr6843Radar::checkDcaAck(quint16 code)
{
    if (!control_) {
        return false;
    }
    bool acked = false;
    while (control_->hasPendingDatagrams()) {
        QByteArray buf;
        buf.resize(int(control_->pendingDatagramSize()));
        const qint64 n = control_->readDatagram(buf.data(), buf.size());
        if (n >= 6 && quint8(buf[0]) == 0x5A && quint8(buf[1]) == 0xA5) {
            const quint16 c = quint16(quint8(buf[2]) | (quint8(buf[3]) << 8));
            if (c == code) {
                acked = true;
            }
        }
    }
    return acked;
}

void Iwr6843Radar::finishStartup()
{
    stage_ = Stage::Streaming;
    emit info(QStringLiteral("[IWR6843] DCA1000 已启动记录，开始收 UDP 数据（%1:%2）")
                  .arg(bindIp_)
                  .arg(dataPort_));
    if (!udpThread_.isRunning()) {
        udpThread_.start();
    }
    // 真机模式：只收 DCA1000（192.168.33.180）的数据包，残留的合成/回放进程
    // 即便还在往 4098 发，也不会混进这份采集。
    QMetaObject::invokeMethod(receiver_, "run", Qt::QueuedConnection,
                              Q_ARG(QString, bindIp_), Q_ARG(int, dataPort_),
                              Q_ARG(qint64, params_.frameBytes()),
                              Q_ARG(int, params_.numAdcSamples),
                              Q_ARG(int, params_.numRx),
                              Q_ARG(QString, dcaIp_));
}

void Iwr6843Radar::onCliData(const QByteArray &data, const QVector<ArrivalMark> &marks)
{
    Q_UNUSED(marks)
    if (data.isEmpty()) {
        return;
    }
    anyCliBytes_ = true;
    appendCliLog(data);
}

void Iwr6843Radar::appendCliLog(const QByteArray &data)
{
    // 按行处理，只解析新到的内容：以前每次都把整个缓冲重新 split 一遍，
    // 同一条 "Ignored: Sensor is already stopped" 会被重复记 6 次，而且往
    // 后越积越多（日志里出现 "Ignored: Sens" 这种半截行）。
    cliPending_.append(data);
    if (cliPending_.size() > 16384) {
        cliPending_.remove(0, cliPending_.size() - 8192);
    }
    for (;;) {
        const int nl = cliPending_.indexOf('\n');
        if (nl < 0) {
            break;
        }
        const QByteArray line = cliPending_.left(nl).trimmed();
        cliPending_.remove(0, nl + 1);
        if (line.isEmpty()) {
            continue;
        }
        if (line.contains("mmwDemo:/>")) {
            promptSeen_ = true;
        }
        if (line.startsWith("Done")) {
            lastLineDone_ = true;
        }
        const bool interesting = line.contains("Error") || line.contains("Ignored")
                                 || line.contains("Calibration") || line.contains("Done")
                                 || line.contains("version") || line.contains("not");
        if (interesting) {
            emit info(QStringLiteral("[IWR6843 CLI] %1").arg(QString::fromLocal8Bit(line)));
        }
        if (line.contains("Error") && !failReported_) {
            failReported_ = true;
            emit errorOccurred(QStringLiteral(
                "[IWR6843] 雷达拒绝了配置：%1。常见原因：每帧数据率超过约 8 MB/s，"
                "或 RF 参数不合法（起始频率 + 斜率×rampEnd 超出 60–64 GHz）。"
                "调小采样点数/脉冲数或降帧率后重试。")
                                   .arg(QString::fromLocal8Bit(line)));
        }
    }
    // 提示符 "mmwDemo:/>" 后面不带换行，会一直留在缓冲尾巴上
    if (cliPending_.endsWith("mmwDemo:/>") || cliPending_.contains("mmwDemo:/>")) {
        promptSeen_ = true;
        if (!cliPending_.endsWith("mmwDemo:/>")) {
            // 提示符后面还有半行：把提示符前的内容留着等换行
            const int idx = cliPending_.lastIndexOf("mmwDemo:/>");
            if (idx > 0) {
                cliPending_.remove(0, idx + 10);
            }
        }
    }
}

void Iwr6843Radar::onSerialError(const QString &text)
{
    // XDS110 的 CDC 一旦卡死只能断电重插，这里只报告不重试
    emit errorOccurred(QStringLiteral("[IWR6843] 串口错误：%1").arg(text));
}

void Iwr6843Radar::onReceiverFrame(const QByteArray &frame, qint64 tsMs, int packetsInFrame,
                                  bool gapFilled)
{
    emit frameReady(frame, tsMs, packetsInFrame, gapFilled);
}

void Iwr6843Radar::onReceiverStats(qint64 frames, qint64 packets, qint64 lost, qint64 bytes,
                                   double fps, double mbps, qint64 gapFrames,
                                   qint64 foreignPackets, qint64 recvBufferBytes)
{
    stats_.frames = frames;
    stats_.packets = packets;
    stats_.lost = lost;
    stats_.bytes = bytes;
    stats_.fps = fps;
    stats_.mbps = mbps;
    stats_.gapFrames = gapFrames;
    stats_.foreignPackets = foreignPackets;
    stats_.recvBufferBytes = recvBufferBytes;
    emit statsTextChanged(statsText());
}

void Iwr6843Radar::onAligned(int dropSamples, double sharpness)
{
    stats_.offsetSamples = dropSamples;
    stats_.aligned = (dropSamples >= 0);
    emit aligned(dropSamples, sharpness);
    emit statsTextChanged(statsText());
}

Iwr6843Stats Iwr6843Radar::stats() const
{
    return stats_;
}

QString Iwr6843Radar::statsText() const
{
    const double lossPct = (stats_.packets + stats_.lost) > 0
                               ? 100.0 * double(stats_.lost) / double(stats_.packets + stats_.lost)
                               : 0.0;
    QString text =
        QStringLiteral("IWR6843: %1 fps · %2 MB/s · 丢包 %3% · 帧 %4 · 坏帧 %5 · 对齐 %6")
            .arg(stats_.fps, 0, 'f', 1)
            .arg(stats_.mbps, 0, 'f', 2)
            .arg(lossPct, 0, 'f', 2)
            .arg(stats_.frames)
            .arg(stats_.gapFrames)
            .arg(stats_.aligned ? QString::number(stats_.offsetSamples)
                                : QStringLiteral("未锁定"));
    if (stats_.foreignPackets > 0) {
        text += QStringLiteral(" · 外来包 %1").arg(stats_.foreignPackets);
    }
    if (stats_.recvBufferBytes > 0) {
        text += QStringLiteral(" · 缓冲 %1 MB")
                    .arg(double(stats_.recvBufferBytes) / (1024.0 * 1024.0), 0, 'f', 1);
    }
    return text;
}
