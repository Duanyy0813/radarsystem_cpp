#pragma once

#include <QByteArray>
#include <QElapsedTimer>
#include <QFile>
#include <QImage>
#include <QObject>
#include <QString>
#include <QStringList>
#include <QTimer>
#include <QVector>

#include "SkyRelyRadar.h"  // SkyRelyFrame：回放点云交给 UI 按当前视角重绘

// ---------------------------------------------------------------------------
// 采集文件夹回放器
//
// 输入是「开始采集」生成的会话目录（video.avi / depth.raw / huawei.dat /
// ti.bin / infrared.raw / skyrely.dat + sync.csv），按 sync.csv 里每一行的
// offsetMs 时间轴把各路已保存的帧重新投给对应的显示链路。
//
// 行与帧号的关系是「该列非空的行」：锚（雷达）每帧都有一行，其余各路缺帧时
// 该列为空、数据文件里也没有对应帧。所以第 k 帧 = 该列第 k 个非空行，回放要
// 给每一路各维护一个游标，不能拿行号直接当帧号。
//
// 只读不写：回放绝不会改写采集目录里的任何文件。
// TI 这一路直接把 ti.bin 的整帧 ADC 交给 Iwr6843RdWorker，不经过 UDP —— 这样
// 现场不需要配 192.168.33.30 网卡，也不会被真实 DCA 进程干扰。
// ---------------------------------------------------------------------------
class CaptureReplay : public QObject
{
    Q_OBJECT

public:
    struct Channel
    {
        bool enabled = false;
        QString file;
        qint64 frameBytes = 0;   // 华为/深度/TI/红外为定长帧；视频由 AVI 索引给出
    };

    struct Summary
    {
        QString dir;
        int frames = 0;              // sync.csv 行数（对齐单元数）
        qint64 durationMs = 0;
        QString refModality;
        Channel video, depth, huawei, ti, infrared, sky;
        int videoWidth = 0;
        int videoHeight = 0;
        QStringList disabled;        // 未保存的通道名（回放在日志里说明）
        QStringList notes;           // 各通道被排除的具体原因（诊断用）
    };

    explicit CaptureReplay(QObject *parent = nullptr);
    ~CaptureReplay() override;

    // 扫描目录、读取 sync.csv、建立各文件的帧索引。失败返回 false 并填 error。
    bool load(const QString &dirPath, QString *error);

    const Summary &summary() const { return summary_; }
    bool isPlaying() const { return timer_.isActive(); }
    void start();
    void stop();

    // 自测/日志用：本次播放已经投递出去的帧数
    qint64 deliveredHuawei() const { return delivered_[0]; }
    qint64 deliveredTi() const { return delivered_[1]; }
    qint64 deliveredVideo() const { return delivered_[2]; }
    qint64 deliveredDepth() const { return delivered_[3]; }
    qint64 deliveredInfrared() const { return delivered_[4]; }
    qint64 deliveredSky() const { return delivered_[5]; }
    // 该通道本次采集一共存了多少帧（= sync.csv 该列非空的行数）
    qint64 storedFrames(int channel) const;
    void resetCounters();

signals:
    // 华为：整帧串口字节（跟旧回放一样交给 ParseWorker 组帧/解析）
    void huaweiFrame(const QByteArray &bytes, qint64 tsMs);
    // TI：整帧原始 ADC（393216 B，直接喂 Iwr6843RdWorker）
    void tiFrame(const QByteArray &adc, qint64 tsMs);
    void videoFrame(const QImage &image, qint64 tsMs);
    void depthFrame(const QImage &image, qint64 tsMs);
    void infraredFrame(const QImage &image, qint64 tsMs);
    // 点云回放只传解析结果；视角/取景由 UI 统一渲染（与实时共用一套交互）。
    void skyFrame(const SkyRelyFrame &frame, qint64 tsMs);
    void progress(int frame, int total);
    void playbackStopped();
    void loopRestarted();   // 一轮播完、准备从头开始（下游解析器应复位）

private slots:
    void tick();

private:
    bool readSync(QString *error);
    bool indexAvi(QString *error);
    // skyrely.dat 是可变长记录（SKYR + 长度 + RangeRes/VelRes + 设备帧），
    // 顺序扫一遍建索引，回放时才能按对齐单元号直接定位。
    bool indexSky(QString *error);
    QByteArray readAt(QFile &file, qint64 offset, qint64 size);
    QImage renderDepth(const QByteArray &z16) const;
    void deliverOne(int index, qint64 tsMs);

    Summary summary_;
    QVector<qint64> offsetsMs_;      // 每个对齐单元相对 t0 的毫秒数
    QVector<quint8> presentMask_;    // 同长度：第 c 位 = 该行第 c 路有帧
    QVector<qint64> aviOffsets_;     // 视频帧索引（第 k 个 = 第 k 个非空 video 行）
    QVector<qint64> aviSizes_;
    QVector<qint64> skyOffsets_;    // 记录里设备帧的起始偏移
    QVector<int> skySizes_;         // 设备帧字节数
    QVector<float> skyRangeRes_;
    QVector<float> skyVelRes_;

    QFile huaweiFile_;
    QFile tiFile_;
    QFile depthFile_;
    QFile infraredFile_;
    QFile skyFile_;
    QFile aviFile_;

    QTimer timer_;
    QElapsedTimer clock_;      // 本轮播放的相对时间轴
    QElapsedTimer wallClock_;  // 全程单调递增，给下游做时间戳（循环回放不能倒退）
    qint64 baseMs_ = 0;
    int next_ = 0;             // 下一个要投的对齐单元（sync.csv 行号）
    int cursor_[6] = {0, 0, 0, 0, 0, 0};   // 各路已投递到数据文件的第几帧
    qint64 loopAt_ = -1;   // >=0 表示本轮播完、等待从头开始
    qint64 delivered_[6] = {0, 0, 0, 0, 0, 0};
};
