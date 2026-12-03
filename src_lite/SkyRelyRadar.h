#pragma once

#include <QByteArray>
#include <QImage>
#include <QObject>
#include <QStringList>
#include <QThread>
#include <QVector>

#include <atomic>

class QSerialPort;

// SkyRely SKY32B750（RC7711C）点云雷达。
//
// 协议（固件 PROG=02，已由 SDK 文档与实抓数据核对）：
//   55 AA | len(4, LE，只算 payload) | time(2) | numTLV(1) | [type(1) | num(2) | num*9]
//   一个目标 9 字节：d1(2,LE)=距离索引、d2(1)=速度索引、d3(1)=方位索引、
//   d4(1)=俯仰索引、pow(4,LE)=绝对功率
// 物理量：
//   r = d1 * RangeRes（设备上报，默认 0.024790 m）
//   v = (d2 - 32) * VelRes（默认 0.125200 m/s）
//   az/el = asin(idx / 64)，idx >= 64 用 (idx - 128) / 64
//   X 前向、Y 横向、Z 高度
// 串口：CP210x，2,000,000 bps；AT+START 开始推流。固件没有 STOP 指令，
// AT+RESET（看门狗复位，复位后 WorkMode=0）是唯一能让设备停下来的方式；
// 串口对象在会话期间长驻，关闭时发 AT+RESET 并确认停流后再关端口。
namespace SkyRelyProtocol {
constexpr quint8 kHead0 = 0x55;
constexpr quint8 kHead1 = 0xAA;
constexpr int kTargetBytes = 9;
constexpr float kDefaultRangeRes = 0.024790f;
constexpr float kDefaultVelRes = 0.125200f;
constexpr int kDefaultBaud = 2000000;
constexpr int kDefaultTimeMs = 20; // AT+TIME，实测帧间隔约 40 ms（约 25 fps）
} // namespace SkyRelyProtocol

struct SkyRelyPoint
{
    float x = 0.0f;        // 前向，m
    float y = 0.0f;        // 横向，m
    float z = 0.0f;        // 高度，m
    float range = 0.0f;    // m
    float velocity = 0.0f; // m/s（正 = 远离）
    float azDeg = 0.0f;
    float elDeg = 0.0f;
    quint32 power = 0;     // 设备原始绝对功率
};

struct SkyRelyFrame
{
    qint64 tsMs = 0;             // 主机墙钟（对齐与 sync.csv 用）
    quint16 deviceTimeMs = 0;    // 设备帧内 time 字段，65536 ms 回卷
    float rangeRes = SkyRelyProtocol::kDefaultRangeRes;
    float velRes = SkyRelyProtocol::kDefaultVelRes;
    int pointCount = 0;
    QByteArray raw;              // 完整设备帧（55 AA 起，含帧头），落盘用
    QVector<SkyRelyPoint> points;
};
Q_DECLARE_METATYPE(SkyRelyFrame)

// 纯解析器（无线程、无 IO）：字节流 -> 完整帧。可同时用于实时串口与回放。
class SkyRelyParser
{
public:
    void reset();

    // 吃一段字节流，返回其中解析出的完整帧。帧间的 ASCII 状态行
    // （RangeRes=… / VelRes=… 等）会被识别并更新分辨率。
    QVector<SkyRelyFrame> feed(const QByteArray &data);

    // 回放用：一段完整帧字节（含 55 AA 帧头）+ 已知分辨率 -> 点集
    static bool parseFrame(const QByteArray &raw, float rangeRes, float velRes,
                           SkyRelyFrame *out);

    float rangeRes() const { return rangeRes_; }
    float velRes() const { return velRes_; }
    QStringList takeStatusLines();

private:
    void scanText(const QByteArray &chunk);

    QByteArray buf_;
    float rangeRes_ = SkyRelyProtocol::kDefaultRangeRes;
    float velRes_ = SkyRelyProtocol::kDefaultVelRes;
    QStringList status_;
};

// 固定显示范围（米）：中心 + 半长。传入后比例固定、且只画范围内的点，
// 预览不会随点云或旋转抖动。
struct SkyRelyViewBox
{
    double centerX = 0.0, centerY = 0.0, centerZ = 0.0;
    double halfX = 0.0, halfY = 0.0, halfZ = 0.0;
};

// 斜视 3D 散点图（X 前向、Y 横向、Z 高度），单像素点，按高度着色。
// 实时与回放共用同一个函数，避免"采集和回放颜色/视角不一致"。
// 现只有界面按固定 viewBox 调用（25 Hz 预览节拍）；viewBox 为空时按当前帧
// 自动取景的分支保留给命令行/调试调用。
QImage renderSkyRelyCloud(const QVector<SkyRelyPoint> &points, float maxRangeM,
                          int size, const QString &overlay,
                          double yawDeg = 35.0, double pitchDeg = 25.0, double zoom = 1.0,
                          const SkyRelyViewBox *viewBox = nullptr);

// 串口工作对象：运行在独立线程里，QSerialPort 只在本线程创建/使用。
class SkyRelyWorker : public QObject
{
    Q_OBJECT
public:
    explicit SkyRelyWorker(QObject *parent = nullptr);
    ~SkyRelyWorker() override;

public slots:
    void openPort(const QString &portName, int baud);
    void closePort();
    // 标定模式：AT+MEAN=00 让设备「不减当前帧静态目标」。设备只在命令模式
    // 收 AT 指令，工作模式下改配置必须复位重开，这里自动处理（断流 2~4 s）。
    void setKeepStaticTargets(bool on);

signals:
    void frameReady(const SkyRelyFrame &frame);
    void info(const QString &text);
    void errorOccurred(const QString &text);
    void stateChanged(bool running);

private slots:
    void onReadyRead();

private:
    void releasePort(bool notify, bool stopDevice);
    // 工作模式下收到的任意字节都会触发固件看门狗复位（复位后 WorkMode=0，
    // 不再推流），所以"停止"就是发 AT+RESET 并等数据流真正安静下来。
    // 返回 true 表示已确认停流（或本来就没在推流）。
    bool stopStreaming(int waitMs);
    void writeLine(const QByteArray &line, int settleMs);
    // 复位 -> 读开机参数表（含 TIME/PROG）-> 只补写不一致的项 ->
    // （TIME 变了才再复位一次）-> START。返回 false 表示设备未进入命令模式。
    bool configureAndStart();
    // 发一条命令并等设备响应里出现 expect（AT+OK / AT+OK= 等），
    // 避免下一条命令在空闲超时之前被并进同一条（固件按空闲切分命令）。
    bool sendAndWait(const QByteArray &cmd, const QByteArray &expect, int timeoutMs);
    bool syncCommandMode(int timeoutMs);
    bool probeFrames(int timeoutMs);
    void consume(const QByteArray &chunk, int *framesOut);
    void emitFrame(SkyRelyFrame frame);

    QSerialPort *port_ = nullptr;
    SkyRelyParser parser_;
    QVector<qint64> stamps_; // 最近 1 s 的帧时刻，算 fps
    int probeFrameCount_ = 0;
    qint64 bytesIn_ = 0;     // 诊断：本次打开读到的原始字节数
    // 握手同步：复位重启期间 readyRead 收到的响应先攒在这里找 AT+OK，
    // 不喂解析器（否则会被当成帧间文本直接丢掉）。
    bool handshake_ = false;
    QByteArray handshakeRx_;
    // 启动探测期间读到的帧只用于判断"是否真的在推流"，不投给 UI/录制：
    // 探测失败会复位设备，提前投递会让上层误以为已启动并开始采集。
    bool suppressFrames_ = true;
    // 标定模式：true = 不扣当前帧静目标（AT+MEAN=00）
    bool keepStatic_ = false;
    QString lastPort_;
    int lastBaud_ = SkyRelyProtocol::kDefaultBaud;
};

// 门面：与主界面同线程，线程/串口生命周期在内部管理。
class SkyRelyRadar : public QObject
{
    Q_OBJECT
public:
    explicit SkyRelyRadar(QObject *parent = nullptr);
    ~SkyRelyRadar() override;

    void start(const QString &portName, int baud = SkyRelyProtocol::kDefaultBaud);
    void stop();
    bool isRunning() const { return running_.load(std::memory_order_acquire); }
    bool isOpening() const { return requested_.load(std::memory_order_acquire) && !isRunning(); }
    qint64 framesEmitted() const { return frames_.load(std::memory_order_relaxed); }
    // 标定模式：不扣当前帧静目标（角反定位）。未连接时记住，下次打开生效；
    // 已连接时自动复位重开设备以应用 AT+MEAN。
    void setKeepStaticTargets(bool on);

    // 自动找 CP210x（VID_10C4&PID_EA60），找不到返回空
    static QString autoPortName();

signals:
    void frameReady(const SkyRelyFrame &frame);
    void info(const QString &text);
    void errorOccurred(const QString &text);
    void stateChanged(bool running);

private:
    QThread thread_;
    SkyRelyWorker *worker_ = nullptr;
    std::atomic<bool> running_{false};
    std::atomic<bool> requested_{false};
    std::atomic<qint64> frames_{0};
};
