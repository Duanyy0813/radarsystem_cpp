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

// ---------------------------------------------------------------------------
// 采集文件夹回放器
//
// 输入是「开始采集」生成的会话目录（video.avi / depth.raw / huawei.dat /
// ti.bin / infrared.raw + sync.csv），按 sync.csv 里每一行的 offsetMs 时间轴
// 把各路已保存的帧重新投给对应的显示链路。与旧的「单文件回放」区别：
//   · 旧回放只读一个 huawei.dat，按固定 10 MB/s 灌给解析器，其它四路空白；
//   · 这里按录制时的真实帧间隔同步回放所有保存过的通道，RD/视频/深度/红外
//     看到的是同一时刻的画面。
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
        Channel video, depth, huawei, ti, infrared;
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
    void resetCounters();

signals:
    // 华为：整帧串口字节（跟旧回放一样交给 ParseWorker 组帧/解析）
    void huaweiFrame(const QByteArray &bytes, qint64 tsMs);
    // TI：整帧原始 ADC（393216 B，直接喂 Iwr6843RdWorker）
    void tiFrame(const QByteArray &adc, qint64 tsMs);
    void videoFrame(const QImage &image, qint64 tsMs);
    void depthFrame(const QImage &image, qint64 tsMs);
    void infraredFrame(const QImage &image, qint64 tsMs);
    void progress(int frame, int total);
    void playbackStopped();
    void loopRestarted();   // 一轮播完、准备从头开始（下游解析器应复位）

private slots:
    void tick();

private:
    bool readSync(QString *error);
    bool indexAvi(QString *error);
    QByteArray readAt(QFile &file, qint64 offset, qint64 size);
    QImage renderDepth(const QByteArray &z16) const;
    void deliverOne(int index, qint64 tsMs);

    Summary summary_;
    QVector<qint64> offsetsMs_;      // 每个对齐单元相对 t0 的毫秒数
    QVector<qint64> aviOffsets_;
    QVector<qint64> aviSizes_;

    QFile huaweiFile_;
    QFile tiFile_;
    QFile depthFile_;
    QFile infraredFile_;
    QFile aviFile_;

    QTimer timer_;
    QElapsedTimer clock_;      // 本轮播放的相对时间轴
    QElapsedTimer wallClock_;  // 全程单调递增，给下游做时间戳（循环回放不能倒退）
    qint64 baseMs_ = 0;
    int next_ = 0;
    qint64 loopAt_ = -1;   // >=0 表示本轮播完、等待从头开始
    qint64 delivered_[5] = {0, 0, 0, 0, 0};
};
