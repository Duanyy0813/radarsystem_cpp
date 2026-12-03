#pragma once

#include <QByteArray>
#include <QJsonObject>
#include <QObject>
#include <QString>
#include <QStringList>
#include <QThread>
#include <QVector>

#include <atomic>

#include "DataArrival.h"

class QTimer;
class QUdpSocket;
class SerialManager;

// ---------------------------------------------------------------------------
// TI IWR6843（xWR68xx）+ DCA1000EVM 采集通道
//
// 与华为雷达（ICLH/ICLT 串口字节流）完全不同的两段链路：
//   配置：串口 COM13（XDS110 Application/User UART，115200）逐行下发 mmwDemo CLI，
//         每行等 "mmwDemo:/>" 提示符（超时 500 ms 继续下一行）——命令中间被截断
//         会被固件当成两条半截命令，配置看起来"回了 Done"其实没生效。
//   数据：DCA1000 把雷达 LVDS 原始 ADC 打成 UDP 1466 B 的包发到 192.168.33.30:4098，
//         每包 = 4 B 包序号 + 6 B 字节计数 + 1456 B 负载，一帧 393,216 B 跨 270 个包，
//         帧边界落在包中间，所以只能按字节流组帧。
//
// 本类负责「配置 + 收包 + 组帧 + 起点对齐」，输出整帧原始 ADC 字节；RD 谱与落盘
// 分别由 Iwr6843RdWorker / Iwr6843Recorder 处理，三者互不依赖。
// ---------------------------------------------------------------------------

// 从 config/*.txt 解析出来的波形参数（见交接文档 3.3 / 5.1）
struct Iwr6843Params
{
    int numAdcSamples = 128;      // profileCfg 第 10 个字段：快时间采样点数
    int numLoops = 64;            // frameCfg 第 3 个字段：每 TX 的慢时间脉冲数
    int numRx = 4;                // channelCfg 第 1 个字段的 bit 数
    int numTx = 3;                // channelCfg 第 2 个字段的 bit 数
    double startFreqGHz = 60.0;   // profileCfg 第 2 个字段
    double slopeMHzPerUs = 97.7;  // profileCfg 第 8 个字段
    double adcRateKsps = 12500.0; // profileCfg 第 11 个字段
    double idleTimeUs = 7.0;      // profileCfg 第 3 个字段
    double adcStartTimeUs = 3.0;  // profileCfg 第 4 个字段
    double rampEndUs = 24.0;      // profileCfg 第 5 个字段
    double framePeriodMs = 50.0;  // frameCfg 第 5 个字段

    QString configText;           // 配置文件原文（写进 metadata，便于事后复现）
    QString configPath;

    // 一帧的 chirp 数（loops × TX），以及与波形强相关的派生量
    int chirpsPerFrame() const { return numLoops * numTx; }
    qint64 frameBytes() const
    {
        return qint64(numAdcSamples) * numLoops * numRx * numTx * 4;
    }
    // 扫频带宽 = 斜率 × ADC 采样时长（MHz/µs × µs = MHz）
    double bandwidthGHz() const
    {
        return slopeMHzPerUs * (double(numAdcSamples) / (adcRateKsps / 1000.0)) / 1000.0;
    }
    double rangeResolutionM() const { return 0.299792458 / (2.0 * bandwidthGHz()); }
    // 与 TI mmwdemo_rfparser.c 相同的中心频率：
    // start + bandwidth/2 + adcStart × slope
    double centerFreqGHz() const
    {
        return startFreqGHz + bandwidthGHz() * 0.5
               + adcStartTimeUs * slopeMHzPerUs / 1000.0;
    }
    // 不模糊距离 = N × 距离分辨率（等价于 c·Fs/(2S)，这里用已在米制下的
    // rangeResolutionM 相乘，避免再混一次单位）
    double maxRangeM() const { return double(numAdcSamples) * rangeResolutionM(); }
    double velocityResolutionMps() const
    {
        // 波长必须用 c=299792458 或 GHz 版的 0.2998——写成 0.2998/(f_GHz*1e9)
        // 会得到 1e-12 m 量级的假波长，速度刻度整体错 1e9 倍。
        // 中心频率要含 bandwidth/2 与 ADC 起始的斜坡偏移（与 TI RF parser 一致）。
        const double lambda = 0.299792458 / centerFreqGHz();
        // T_obs = numLoops × 同一 TX 的慢时间间隔。TDM MIMO 下三个 TX 轮流发，
        // 所以同一 TX 的相邻 chirp 隔了 numTx 个 chirp 周期。
        return lambda / (2.0 * numLoops * slowTimeIntervalUs() * 1e-6);
    }
    // 一个 chirp 的重复周期 = idle + ramp。rampEndTime 是斜坡的总时长
    // （ADC 采样在斜坡内完成：adcStartTime + numAdcSamples/Fs < rampEndTime），
    // 与 TI mmwdemo_rfparser.c 的 chirpInterval 定义一致；不能再把
    // adcStartTime 和采样时长加一遍，否则速度刻度整体偏小 43%。
    double chirpTimeUs() const { return idleTimeUs + rampEndUs; }
    // 同一 TX 的慢时间采样间隔（TDM：三个 TX 轮流，所以要乘 numTx）
    double slowTimeIntervalUs() const { return double(numTx) * chirpTimeUs(); }
    double maxVelocityMps() const
    {
        const double lambda = 0.299792458 / centerFreqGHz();
        return lambda / (4.0 * slowTimeIntervalUs() * 1e-6);
    }
    // RD 谱的速度维点数 = numLoops（当前 64），与采样数一致、不补零。
    // 每个 bin 的速度间隔就是真实分辨率 velocityResolutionMps()。
    int rdVelocityBins() const { return numLoops; }
    double rdVelocityResolutionMps() const { return velocityResolutionMps(); }
    double dataRateMBps() const
    {
        return double(frameBytes()) / (framePeriodMs / 1000.0) / 1e6;
    }
    QString describe() const;
    QJsonObject toJson() const;
};

// 解析配置文件；失败时 error 里写清哪一行不完整
bool parseIwr6843Config(const QString &path, Iwr6843Params *out, QString *error);

// 采集统计（UDP 线程写、主线程读）
struct Iwr6843Stats
{
    qint64 frames = 0;      // 完整帧数
    qint64 packets = 0;     // 收到的 DCA 包数
    qint64 lost = 0;        // 按序号推断出的丢失包数
    qint64 bytes = 0;       // 收到的负载字节数
    qint64 gapFrames = 0;   // 组装时补过零的坏帧数（丢包被填平的那几帧）
    qint64 foreignPackets = 0; // 非 DCA 源地址的包数（真机模式直接丢弃，不参与组帧）
    // 操作系统实际给的 UDP 收缓冲（字节）。Windows 会静默截断过大的 SO_RCVBUF，
    // 状态栏显示实际值，换机后一眼能看出是不是被系统限到了几十 KB。
    qint64 recvBufferBytes = 0;
    double fps = 0.0;       // 最近一个统计窗口的帧率
    double mbps = 0.0;      // 最近一个统计窗口的负载数据率（MB/s）
    int offsetSamples = -1; // 流起点对齐偏移（样本数），-1 = 尚未锁定
    bool aligned = false;
};

// UDP 接收 + 按包头累计字节数组帧。跑在自己的线程里（阻塞 waitForReadyRead 循环），
// 与 RealSenseWorker 同一套「线程 start -> 槽里死循环」的做法。
// 正常情况下帧边界由 DCA1000 包头的累计字节数直接给出（确定性）；只有遇到
// 字节计数全 0 的老回放工具才退回距离谱锐度搜索。
class Iwr6843UdpReceiver : public QObject
{
    Q_OBJECT

public:
    explicit Iwr6843UdpReceiver(QObject *parent = nullptr);

public slots:
    // bindIp 形如 192.168.33.30；收到一帧就发 frameReady。
    // allowedSourceIp 非空时只接收该源地址（真机 = DCA1000 的 192.168.33.180），
    // 留空则接收任意源（只听模式，给 fake_dca.py / replay_dca.py 用）。
    void run(const QString &bindIp, int port, qint64 frameBytes,
             int numSamples, int numRx, const QString &allowedSourceIp);
    void requestStop() { stop_.store(true, std::memory_order_release); }

signals:
    // frame 已按「流起点对齐」裁好，字节数恒等于 frameBytes；
    // gapFilled=true 表示组装这一帧时补过零（中途丢包），相位已不连续
    void frameReady(const QByteArray &frame, qint64 tsMs, int packetsInFrame, bool gapFilled);
    void aligned(int dropSamples, double sharpness);
    void statsChanged(qint64 frames, qint64 packets, qint64 lost, qint64 bytes,
                      double fps, double mbps, qint64 gapFrames, qint64 foreignPackets,
                      qint64 recvBufferBytes);
    void errorOccurred(const QString &text);
    void finished();

private:
    std::atomic_bool stop_{false};
};

// 控制器（主线程）：串口配置 + DCA1000 命令 + 生命周期
class Iwr6843Radar : public QObject
{
    Q_OBJECT

public:
    explicit Iwr6843Radar(QObject *parent = nullptr);
    ~Iwr6843Radar() override;

    // XDS110 的 MI_00（Application/User UART）才是 CLI 口；MI_03 是辅助数据口，
    // 两个口 VID/PID 相同，只能靠端口描述区分。认不出来时退回全部串口。
    static QStringList listCliPorts();
    static QString findCliPort();

    bool isRunning() const { return running_; }
    const Iwr6843Params &params() const { return params_; }
    Iwr6843Stats stats() const;
    QString statsText() const;
    QString bindIp() const { return bindIp_; }

    // 打开 CLI 口 -> 逐行下发配置 -> sensorStart -> DCA 初始化 -> RECORD_START
    // 全过程异步（定时器驱动），返回 true 只代表参数与端口可用；真正的进度看 info。
    bool start(const QString &port, const QString &configPath, const QString &bindIp,
               QString *error);
    // 只起 UDP 接收（不做 CLI 配置、不发 DCA 命令）。给合成数据/回放验证用：
    // 雷达 CDC 卡死或没接硬件时，用它验证「组帧 -> 对齐 -> RD -> 落盘」这条链路。
    bool startListenOnly(const QString &configPath, const QString &bindIp, QString *error);
    // RECORD_STOP + sensorStop + 关 socket。可重复调用。
    void stop();

signals:
    void info(const QString &text);
    void errorOccurred(const QString &text);
    void stateChanged(bool running);
    // 每一帧对齐后的原始 ADC（frameBytes 字节，chirp -> RX -> sample，I0 I1 Q0 Q1）
    void frameReady(const QByteArray &frame, qint64 tsMs, int packetsInFrame, bool gapFilled);
    void statsTextChanged(const QString &text);
    void aligned(int dropSamples, double sharpness);

private slots:
    void onCliData(const QByteArray &data, const QVector<ArrivalMark> &marks);
    void onSerialError(const QString &text);
    void onTimerStep();
    void onReceiverFrame(const QByteArray &frame, qint64 tsMs, int packetsInFrame,
                         bool gapFilled);
    void onReceiverStats(qint64 frames, qint64 packets, qint64 lost, qint64 bytes,
                         double fps, double mbps, qint64 gapFrames, qint64 foreignPackets,
                         qint64 recvBufferBytes);
    void onAligned(int dropSamples, double sharpness);

private:
    enum class Stage {
        Idle,
        CliConfig,   // 逐行下发配置
        DcaInit,     // DCA1000 初始化命令
        Streaming    // 已在收数据
    };

    void sendNextConfigLine();
    void sendNextDcaCommand();
    void sendRecordStop();   // teardown 用：直接补发一条 RECORD_STOP
    void finishStartup();
    void teardown(const QString &reason);
    void appendCliLog(const QByteArray &data);
    QByteArray dcaCommand(quint16 cmd, const QByteArray &body) const;
    bool checkDcaAck(quint16 code);

    Iwr6843Params params_;
    bool running_ = false;
    Stage stage_ = Stage::Idle;

    SerialManager *serial_ = nullptr;
    QThread serialThread_;
    QStringList configLines_;
    int configIdx_ = 0;
    qint64 lineSentAtMs_ = 0;
    bool promptSeen_ = false;
    bool anyCliBytes_ = false;  // 有没有收到过任何 CLI 回应（判断端口选错）
    bool lastLineDone_ = false; // 上一行是否回了 Done
    bool cliOpened_ = false;    // CLI 口是否已打开（整个会话保持打开，见 teardown 注释）
    QByteArray cliPending_;     // 未凑满一行的 CLI 回显（提示符不带换行）

    QVector<QByteArray> dcaQueue_;
    QVector<quint16> dcaCodes_;
    int dcaIdx_ = 0;
    qint64 dcaSentAtMs_ = 0;
    QUdpSocket *control_ = nullptr;   // 192.168.33.30:4096 -> 192.168.33.180:4096
    QString bindIp_;
    QString dcaIp_ = QStringLiteral("192.168.33.180");
    int controlPort_ = 4096;
    int dataPort_ = 4098;

    QThread udpThread_;
    Iwr6843UdpReceiver *receiver_ = nullptr;

    QTimer *stepTimer_ = nullptr;
    Iwr6843Stats stats_;
    qint64 startedAtMs_ = 0;
    bool failReported_ = false;

    static constexpr int kPromptTimeoutMs = 500;
    static constexpr int kLineGapMs = 20;
    static constexpr int kDcaGapMs = 20;
};
