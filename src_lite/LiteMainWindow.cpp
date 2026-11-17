#include "LiteMainWindow.h"

#include "CameraSync.h"
#include "CaptureReplay.h"
#include "CountdownAnnouncer.h"
#include "Iwr6843Radar.h"
#include "Iwr6843RdWorker.h"
#include "Iwr6843Recorder.h"
#include "LogManager.h"
#include "ParseWorker.h"
#include "RdWorker.h"
#include "RecordingManager.h"

#include "AppPaths.h"

#include <QCheckBox>
#include <QBuffer>
#include <QComboBox>
#include <QCoreApplication>
#include <QDateTime>
#include <QDir>
#include <QElapsedTimer>
#include <QFile>
#include <QFileDialog>
#include <QFileInfo>
#include <QFontMetrics>
#include <QGroupBox>
#include <QHBoxLayout>
#include <QJsonObject>
#include <QLabel>
#include <QMessageBox>
#include <QPixmap>
#include <QPushButton>
#include <QRegularExpression>
#include <QResizeEvent>
#include <QScreen>
#include <QSerialPortInfo>
#include <QSpinBox>
#include <QTextCursor>
#include <QTextEdit>
#include <QVBoxLayout>
#include <QWidget>

#include <algorithm>
#include <cstdio>
#include <memory>

namespace
{
const QByteArray kCmdHeader = QByteArray::fromHex("FDFCFBFA");
const QByteArray kCmdTrailer = QByteArray::fromHex("04030201");

bool isRadarCommandFrame(const QByteArray &bytes)
{
    return bytes.size() >= 10 && bytes.startsWith(kCmdHeader) && bytes.endsWith(kCmdTrailer);
}

// 采集目录只留数据文件 + sync.csv，自检要的帧数/尺寸直接从 AVI 头读，
// 不再依赖 metadata.json。偏移与 MjpegAviWriter 写头时一致（dwTotalFrames
// 在 avih+16，即文件 48；dwWidth/dwHeight 在 64/68）。
struct AviHeadInfo {
    int frames = 0;
    int width = 0;
    int height = 0;
};
AviHeadInfo readAviHead(const QString &path)
{
    AviHeadInfo info;
    QFile f(path);
    if (!f.open(QIODevice::ReadOnly)) {
        return info;
    }
    const QByteArray h = f.read(224);
    f.close();
    if (h.size() < 224) {
        return info;
    }
    auto u32 = [&h](int pos) -> quint32 {
        return quint32(quint8(h.at(pos))) | (quint32(quint8(h.at(pos + 1))) << 8)
               | (quint32(quint8(h.at(pos + 2))) << 16)
               | (quint32(quint8(h.at(pos + 3))) << 24);
    };
    info.frames = int(u32(48));
    info.width = int(u32(64));
    info.height = int(u32(68));
    return info;
}

// 小屏布局验证用：不插摄像头也能灌一段与 RealSense 运行时等长的状态串
QString diagnosticLongCamText()
{
    return QStringLiteral(
        "Cam: RealSense 双流 1920x1080@30 + Z16 深度 | 30 fps | 缓冲 3 帧 | "
        "对齐≤17 ms | 预览延迟 45 ms | 落盘对齐 +3 ms | 深度中心 1.23 m | "
        "RGB/深度时差 8 ms | SDK 交付 1234 / 处理 1230（积压 4） | 深度滞后 2 帧");
}

// 日志用的命令描述，例如 cmd=0x0012 sub=0x0001
QString describeCommandFrame(const QByteArray &bytes)
{
    if (!isRadarCommandFrame(bytes)) {
        return QStringLiteral("text");
    }
    const quint16 cmd = static_cast<quint8>(bytes.at(6))
                        | (static_cast<quint8>(bytes.at(7)) << 8);
    QString label = QStringLiteral("cmd=0x%1").arg(cmd, 4, 16, QLatin1Char('0'));
    const bool hasSubId = cmd == 0x0001 || cmd == 0x0012 || cmd == 0x0014 || cmd == 0x0016
                          || cmd == 0x0020;
    if (hasSubId && bytes.size() >= 12) {
        const quint16 sub = static_cast<quint8>(bytes.at(8))
                            | (static_cast<quint8>(bytes.at(9)) << 8);
        label += QStringLiteral(" sub=0x%1").arg(sub, 4, 16, QLatin1Char('0'));
    }
    return label;
}

// 四个传感器画面：等宽、正方形、整体居中。
//
// 不用 layout 的 heightForWidth：行高富余时 QBoxLayout 会把子项拉高（sizePolicy
// 允许伸展），四块就成了竖长条。这里自己算几何，边长取「等分宽度」和「可用高度」
// 的较小值，四块必然一样大、也都是 1:1。
class SquareViewRow : public QWidget
{
public:
    explicit SquareViewRow(QWidget *parent = nullptr) : QWidget(parent) {}

    void setViews(const QVector<QPair<QString, QLabel *>> &views)
    {
        views_ = views;
        for (const auto &v : views_) {
            auto *cap = new QLabel(v.first, this);
            cap->setStyleSheet(QStringLiteral("color:#444; font-weight:bold;"));
            caps_.append(cap);
            v.second->setParent(this);
            v.second->show();
        }
        relayout();
    }

    QSize sizeHint() const override
    {
        const int n = std::max(1, int(views_.size()));
        return QSize(n * 260 + (n - 1) * kGap, 260 + kCaptionH);
    }
    QSize minimumSizeHint() const override
    {
        const int n = std::max(1, int(views_.size()));
        return QSize(n * 150 + (n - 1) * kGap, 150 + kCaptionH);
    }

protected:
    void resizeEvent(QResizeEvent *) override { relayout(); }

private:
    static constexpr int kGap = 8;       // 块间距
    static constexpr int kCaptionH = 20; // 标题行高

    void relayout()
    {
        const int n = views_.size();
        if (n <= 0) {
            return;
        }
        const int side = std::max(80, std::min((width() - kGap * (n - 1)) / n,
                                               height() - kCaptionH));
        const int rowW = side * n + kGap * (n - 1);
        int x = (width() - rowW) / 2;
        const int y = std::max(0, (height() - kCaptionH - side) / 2);
        for (int i = 0; i < n; ++i) {
            caps_.at(i)->setGeometry(x, y, side, kCaptionH);
            views_.at(i).second->setGeometry(x, y + kCaptionH, side, side);
            x += side + kGap;
        }
    }

    QVector<QPair<QString, QLabel *>> views_;
    QVector<QLabel *> caps_;
};
} // namespace

LiteMainWindow::LiteMainWindow(QWidget *parent)
    : QMainWindow(parent)
{
    qRegisterMetaType<RadarFrame>("RadarFrame");
    buildUi();
    buildDataPipeline();

    // ---- 串口线程 ----
    // 雷达推流时 readyRead 密度极高（10+ MB/s 每秒上千次），必须与 UI 隔离；
    // 串口线程只是读+转发，占用很低，抬到高优先级不会饿死界面，
    // 但能避免 GUI 一次缩放（十几毫秒）把驱动缓冲堵到溢出丢字节。
    serialThread_ = new QThread(this);
    serialThread_->setObjectName(QStringLiteral("radar-serial"));
    serialManager_ = new SerialManager();
    serialManager_->moveToThread(serialThread_);
    connect(serialThread_, &QThread::finished, serialManager_, &QObject::deleteLater);
    serialThread_->start(QThread::HighPriority);

    // 字节直达解析线程（不经主线程中转）；主线程只收一份用于统计
    connect(serialManager_, &SerialManager::dataReceived,
            parseWorker_, &ParseWorker::enqueueData, Qt::QueuedConnection);
    connect(serialManager_, &SerialManager::dataReceived,
            this, &LiteMainWindow::onSerialData, Qt::QueuedConnection);
    // 采集落盘同样不走主线程：串口线程直接判断 + 投递到写线程。
    // 主线程只留统计（每秒几十个事件），界面卡顿不再把原始字节堵在事件队列里。
    connect(serialManager_, &SerialManager::dataReceived,
            recorder_, &RecordingManager::onRawSerial, Qt::DirectConnection);
    connect(serialManager_, &SerialManager::serialError, this, [this](const QString &text) {
        logMessage(QStringLiteral("[Serial] 错误: %1").arg(text));
    });
    connect(serialManager_, &SerialManager::stateChanged, this, [this](bool opened) {
        connectButton_->setEnabled(!opened);
        disconnectButton_->setEnabled(opened);
        portCombo_->setEnabled(!opened);
        baudCombo_->setEnabled(!opened);
        if (!opened) {
            setStatusText(cfgStatusLabel_, QStringLiteral("串口: 未连接"));
        }
    });

    // ---- 命令序列 ----
    // sendBytes 带默认参数 QString*，不能直接当单参数槽用，这里包一层顺便处理失败
    connect(&commandSequencer_, &CommandSequencer::writeRequested, this,
            [this](const QByteArray &bytes) {
                QString err;
                if (!serialManager_->sendBytes(bytes, &err)) {
                    logMessage(QStringLiteral("[CFG] 发送失败: %1，序列中止").arg(err));
                    commandSequencer_.abort();
                    setSerialLowLatency(false);
                }
            });
    connect(&commandSequencer_, &CommandSequencer::drainRequested,
            serialManager_, &SerialManager::clearInputBuffer);
    connect(&commandSequencer_, &CommandSequencer::logLine, this, &LiteMainWindow::logMessage);
    connect(&commandSequencer_, &CommandSequencer::itemStarted, this,
            [this](int index, const QString &label) {
                logMessage(QStringLiteral("[CFG] -> #%1 %2").arg(index + 1).arg(label));
                setStatusText(cfgStatusLabel_, QStringLiteral("配置中: #%1 / %2")
                                             .arg(index + 1)
                                             .arg(pendingCommands_.size()));
                // 命令是 ACK 锁步的，串口若按推流阶段那样每 8 ms 才交一批，
                // 几十条命令会平白多出几百毫秒
                setSerialLowLatency(true);
            });
    connect(&commandSequencer_, &CommandSequencer::itemFinished, this,
            [this](int index, bool ok, int status, int retries) {
                if (ok) {
                    logMessage(QStringLiteral("[CFG] <- ACK #%1%2")
                                   .arg(index + 1)
                                   .arg(retries > 0 ? QStringLiteral("（重试 %1 次）").arg(retries)
                                                    : QString()));
                } else {
                    logMessage(QStringLiteral("[CFG] <- #%1 %2")
                                   .arg(index + 1)
                                   .arg(status >= 0
                                            ? QStringLiteral("错误码 0x%1").arg(status, 2, 16, QLatin1Char('0'))
                                            : QStringLiteral("无响应，已跳过")));
                }
            });
    connect(&commandSequencer_, &CommandSequencer::sequenceFinished, this,
            [this](int sent, int failed) {
                // 配置阶段收到的都是 ACK，数据阶段才开始推 ICLH 帧：
                // 这里复位解析器，把缓冲里的 ACK 字节和配置前的半帧清掉
                QMetaObject::invokeMethod(parseWorker_, "resetParser", Qt::QueuedConnection);
                setSerialLowLatency(false);
                setStatusText(cfgStatusLabel_, QStringLiteral("配置完成: 成功 %1 / 失败 %2").arg(sent).arg(failed));
                logMessage(QStringLiteral("[CFG] 配置下发完成（成功 %1 / 失败 %2），解析器已复位，"
                                          "等待数据流（固定帧长 %3 chirps）")
                               .arg(sent)
                               .arg(failed)
                               .arg(RadarProtocol::kChirpsPerFrame));
            });

    // ---- 界面交互 ----
    connect(refreshPortButton_, &QPushButton::clicked, this, &LiteMainWindow::refreshPorts);
    connect(connectButton_, &QPushButton::clicked, this, &LiteMainWindow::onConnectClicked);
    connect(disconnectButton_, &QPushButton::clicked, this, &LiteMainWindow::onDisconnectClicked);
    connect(officialConfigButton_, &QPushButton::clicked, this, &LiteMainWindow::startOfficialConfig);
    connect(loadCmdButton_, &QPushButton::clicked, this, &LiteMainWindow::loadCommandsFromFile);
    connect(sendCmdButton_, &QPushButton::clicked, this, &LiteMainWindow::sendPendingCommands);
    connect(stopCmdButton_, &QPushButton::clicked, this, &LiteMainWindow::stopRadar);
    connect(continueCmdButton_, &QPushButton::clicked, this, &LiteMainWindow::continueRadar);
    connect(cameraRefreshButton_, &QPushButton::clicked, this, &LiteMainWindow::refreshCameras);
    connect(cameraButton_, &QPushButton::clicked, this, &LiteMainWindow::onCameraStartClicked);
    connect(infraredButton_, &QPushButton::clicked, this, &LiteMainWindow::onInfraredStartClicked);
    connect(recordButton_, &QPushButton::clicked, this, &LiteMainWindow::onRecordClicked);
    connect(loadDataButton_, &QPushButton::clicked, this, &LiteMainWindow::loadDataFile);
    // 深度与视频成对产生（同一次 frameset），所以两个开关必须同开同关：
    // 只有 RGB 帧到了才会写对应那帧的深度，单独开深度没有意义
    connect(saveDepthCheck_, &QCheckBox::toggled, this, [this](bool on) {
        if (on && !saveVideoCheck_->isChecked()) {
            saveVideoCheck_->setChecked(true);
        }
    });
    connect(saveVideoCheck_, &QCheckBox::toggled, this, [this](bool on) {
        if (!on && saveDepthCheck_->isChecked()) {
            saveDepthCheck_->setChecked(false);
        }
    });

    // ---- 采集文件夹回放：五路同步投给上面已经建好的显示链路 ----
    replay_ = new CaptureReplay(this);
    connect(replay_, &CaptureReplay::huaweiFrame, this, &LiteMainWindow::onReplayHuawei);
    connect(replay_, &CaptureReplay::tiFrame, this, &LiteMainWindow::onReplayTi);
    connect(replay_, &CaptureReplay::videoFrame, this, &LiteMainWindow::onReplayVideo);
    connect(replay_, &CaptureReplay::depthFrame, this, &LiteMainWindow::onReplayDepth);
    connect(replay_, &CaptureReplay::infraredFrame, this, &LiteMainWindow::onReplayInfrared);
    connect(replay_, &CaptureReplay::progress, this, &LiteMainWindow::onReplayProgress);
    connect(replay_, &CaptureReplay::playbackStopped, this, &LiteMainWindow::onReplayStopped);
    connect(replay_, &CaptureReplay::loopRestarted, this, [this]() {
        // 重新从头喂字节流前先复位解析器：帧号会回到 1，不复位会被当成跳帧
        QMetaObject::invokeMethod(parseWorker_, "resetParser", Qt::QueuedConnection);
        logMessage(QStringLiteral("[回放] 已播完一轮，从头开始"));
    });
    connect(&replaySelfTestTimer_, &QTimer::timeout, this, [this]() {
        if (!replaySelfTest_) {
            return;
        }
        const qint64 elapsed = QDateTime::currentMSecsSinceEpoch() - replaySelfTestStartMs_;
        const auto &s = replay_->summary();
        // 只校验目录里实际保存了数据的通道
        bool got = true;
        if (s.huawei.enabled && replay_->deliveredHuawei() <= 0) got = false;
        if (s.ti.enabled && replay_->deliveredTi() <= 0) got = false;
        if (s.video.enabled && replay_->deliveredVideo() <= 0) got = false;
        if (s.depth.enabled && replay_->deliveredDepth() <= 0) got = false;
        if (s.infrared.enabled && replay_->deliveredInfrared() <= 0) got = false;
        // 光投递不算数：RD worker 异步算谱，必须真的出图才算这一路回放成功
        bool rdOk = true;
        if (s.huawei.enabled && lastRdImage_.isNull()) rdOk = false;
        if (s.ti.enabled && lastIwrRdImage_.isNull()) rdOk = false;
        // 跑满指定时长：短目录会进入循环回卷，能顺带验证循环不崩、不丢路
        if (elapsed >= qMax(1500, replaySelfTestSeconds_ * 1000)) {
            replaySelfTestTimer_.stop();
            replay_->stop();
            std::printf("REPLAY-SELFTEST: 帧数=%d 时长=%lld ms "
                        "投递 huawei=%lld ti=%lld video=%lld depth=%lld ir=%lld\n",
                        s.frames, static_cast<long long>(s.durationMs),
                        static_cast<long long>(replay_->deliveredHuawei()),
                        static_cast<long long>(replay_->deliveredTi()),
                        static_cast<long long>(replay_->deliveredVideo()),
                        static_cast<long long>(replay_->deliveredDepth()),
                        static_cast<long long>(replay_->deliveredInfrared()));
            std::printf("REPLAY-SELFTEST: RD 出图 huawei=%d ti=%d\n",
                        int(!lastRdImage_.isNull()), int(!lastIwrRdImage_.isNull()));
            std::printf("REPLAY-SELFTEST: %s\n", (got && rdOk) ? "PASS" : "FAIL");
            std::fflush(stdout);
            QCoreApplication::quit();
        }
    });

    connect(&rateTimer_, &QTimer::timeout, this, &LiteMainWindow::updateStatus);
    rateTimer_.start(1000);

    // 视频预览走独立实时时钟，不再由雷达帧驱动。
    //
    // 以前这里是「雷达帧按时到达就跳过，只在雷达停流 500 ms 后才实时显示」，
    // 于是雷达一推流，画面就改成在 deliverAlignedFrame 里跟雷达帧一起画。
    // 那条路径上屏幕更新时刻 = 雷达帧处理完的时刻，而雷达帧从串口收到整帧、
    // 解析、FFT 出 RD 谱要几百毫秒 —— 这段延迟被原样搬到了画面上，用户看到
    // 的就是"动作慢半拍"。采集落盘的对齐语义与预览无关（仍然按雷达帧时间戳
    // 取最近邻），所以预览完全可以只用最新帧。
    //
    // 33 ms 对应 30 fps。转换线程的预览图有 40 ms 的缩放节流，这里取到的可能
    // 是同一张，靠 lastPaintedCamTsMs_ 判重避免白做一次缩放。
    cameraLiveTimer_.setInterval(33);
    cameraLiveTimer_.setTimerType(Qt::PreciseTimer);
    connect(&cameraLiveTimer_, &QTimer::timeout, this, [this]() {
        if (!cameraSync_ || !cameraSync_->isRunning()) {
            return;
        }
        // 深度图与 RGB 同帧到达，但独立判重：RGB 可能因转换积压被丢，
        // 深度预览仍应跟着 SDK 走，不能绑在 latestFrame() 的判重上。
        if (realSenseMode_ && lastDepthTsMs_ != lastPaintedDepthTsMs_) {
            lastPaintedDepthTsMs_ = lastDepthTsMs_;
            paintDepth();
        }
        qint64 ts = 0;
        const QImage live = cameraSync_->latestFrame(&ts);
        if (live.isNull() || ts == lastPaintedCamTsMs_) {
            return; // 没有新画面：不重绘，也不刷新延迟数字
        }
        lastPaintedCamTsMs_ = ts;
        lastCamImage_ = live;
        paintVideo();
    });
    cameraLiveTimer_.start();

    connect(&dataFeedTimer_, &QTimer::timeout, this, &LiteMainWindow::feedLoadedData);

    // ---- IWR6843 通道（与华为雷达并行，互不依赖）----
    iwr_ = new Iwr6843Radar(this);
    iwrRecorder_ = new Iwr6843Recorder(this);
    iwrRdWorker_ = new Iwr6843RdWorker();
    iwrRdWorker_->moveToThread(&iwrRdThread_);
    connect(&iwrRdThread_, &QThread::finished, iwrRdWorker_, &QObject::deleteLater);
    iwrRdThread_.setObjectName(QStringLiteral("iwr6843-rd"));
    // RD 是纯计算，算慢了只会让谱图少刷几帧；UDP 收包一旦被抢就会真丢包，
    // 所以这里保持普通优先级，把高优先级留给 iwr6843-udp 收包线程。
    iwrRdThread_.start();

    connect(iwrRefreshButton_, &QPushButton::clicked, this, &LiteMainWindow::refreshIwrPorts);
    connect(iwrStartButton_, &QPushButton::clicked, this, &LiteMainWindow::onIwrStartClicked);
    connect(iwrStopButton_, &QPushButton::clicked, this, &LiteMainWindow::onIwrStopClicked);
    connect(iwr_, &Iwr6843Radar::info, this, &LiteMainWindow::logMessage);
    connect(iwr_, &Iwr6843Radar::errorOccurred, this, [this](const QString &text) {
        logMessage(text);
        setStatusText(iwrStatusLabel_, QStringLiteral("IWR6843: %1").arg(text));
    });
    connect(iwr_, &Iwr6843Radar::stateChanged, this, [this](bool running) {
        iwrStartButton_->setEnabled(!running);
        iwrStopButton_->setEnabled(running);
        iwrPortCombo_->setEnabled(!running);
        iwrRefreshButton_->setEnabled(!running);
        if (!running) {
            // 只清界面上的图，保留 lastIwrRdImage_：自测是在停流之后才核对并
            // 导出最后一帧的（IWR_RD_DUMP），这里清掉就永远是空图。
            iwrRdLabel_->setPixmap(QPixmap());
            iwrRdLabel_->setText(QStringLiteral("IWR6843 RD 谱"));
            // 停流后别把最后一帧的读数留在状态栏上，会让人以为还在更新。
            // 峰值字段不清：自测要在停流之后才核对它（清掉就把校验结果变成 -1）
            iwrStatsText_.clear();
            setStatusText(iwrStatusLabel_, QStringLiteral("IWR6843: 已停止"));
        }
    });
    connect(iwr_, &Iwr6843Radar::statsTextChanged, this, &LiteMainWindow::onIwrStatsText);
    connect(iwr_, &Iwr6843Radar::aligned, this, &LiteMainWindow::onIwrAligned);
    // 落盘同样不走主线程：UDP 收包线程直接调记录器（DirectConnection），
    // 记录器只做一次原子判断 + 投递到自己的写线程。
    // （以前是 frameReady -> 主线程 onIwrFrame -> 记录器，UI 一卡就把 20 帧/秒
    //   的 393 KB 全堆在事件队列里，落盘时间轴跟着抖。）
    connect(iwr_, &Iwr6843Radar::frameReady, iwrRecorder_, &Iwr6843Recorder::saveFrame,
            Qt::DirectConnection);
    // RD 直接从收包线程送进 RD 线程：不经过主线程，少一次 393 KB 拷贝和一次
    // 事件循环中转。
    connect(iwr_, &Iwr6843Radar::frameReady, iwrRdWorker_,
            [w = iwrRdWorker_](const QByteArray &frame, qint64 tsMs, int, bool gapFilled) {
                w->enqueueFrame(frame, tsMs, gapFilled);
            },
            Qt::QueuedConnection);
    connect(iwrRdWorker_, &Iwr6843RdWorker::rdImageReady, this, &LiteMainWindow::onIwrRdImage,
            Qt::QueuedConnection);
    connect(iwrRdWorker_, &Iwr6843RdWorker::rdPeakReady, this, &LiteMainWindow::onIwrRdPeak,
            Qt::QueuedConnection);
    connect(iwrRecorder_, &Iwr6843Recorder::progress, this, [this](int frames, qint64 bytes) {
        iwrStatusLabel_->setToolTip(QStringLiteral("已落盘 %1 帧 / %2 MB")
                                        .arg(frames)
                                        .arg(double(bytes) / 1e6, 0, 'f', 1));
    });
    connect(iwrRecorder_, &Iwr6843Recorder::errorOccurred, this, &LiteMainWindow::logMessage);
    connect(iwrRecorder_, &Iwr6843Recorder::finished, this,
            [this](const QString &dir, int frames, qint64 bytes) {
                logMessage(QStringLiteral("[IWR6843] 本会话停止收帧：%1 帧 / %2 MB → %3")
                               .arg(frames)
                               .arg(double(bytes) / 1e6, 0, 'f', 1)
                               .arg(dir));
                // 会话模式下这些帧还在对齐队列里，真正写进 ti.bin 的帧数要等
                // record-writer 收尾：ti.bin 与其余三路在同一会话目录里对齐落盘。
                if (iwrSelfTest_) {
                    verifyIwrSelfTest(dir, frames, bytes);
                }
            });

    iwrSelfTestTimer_.setInterval(500);
    connect(&iwrSelfTestTimer_, &QTimer::timeout, this, [this]() { tickIwrSelfTest(); });
    connect(&sessionSelfTestTimer_, &QTimer::timeout, this, [this]() { tickSessionSelfTest(); });
    irSelfTestTimer_.setInterval(200);
    connect(&irSelfTestTimer_, &QTimer::timeout, this, [this]() { tickInfraredSelfTest(); });

    iwrConfigPath_ = resolveIwrConfigPath();
    refreshIwrPorts();

    refreshPorts();
    refreshCameras();

    logMessage(QStringLiteral("[启动] RadarSystem Lite —— 只做参数配置 / 数据解析 / 视频与 RD 谱采集"));
    // 三路传感器各走自己的线程链，主线程只做界面与采集调度。把这张表打出来，
    // 现场怀疑"谁拖了谁"时能直接对着任务管理器的线程名核对，不用猜。
    logMessage(QStringLiteral("[线程] 摄像头 camera-capture(采集) → camera-convert(转码) → record-writer"));
    logMessage(QStringLiteral("[线程] 华为雷达 radar-serial(读口) → radar-parse(组帧) → radar-rd(谱) → record-writer"));
    logMessage(QStringLiteral("[线程] TI 雷达 iwr6843-cli(配置) · iwr6843-udp(收帧) → iwr6843-rd(谱) · iwr6843-writer(落盘)"));
    logMessage(QStringLiteral("[线程] 主线程只做界面刷新与采集开关；三路的数据与落盘都不经过它"));
    if (LogManager::instance().isOpen()) {
        logMessage(QStringLiteral("[启动] 运行日志: %1").arg(LogManager::instance().filePath()));
    }
}

LiteMainWindow::~LiteMainWindow()
{
    commandSequencer_.abort();
    if (announcer_) {
        announcer_->stopSpeaking();
    }
    if (recorder_ && recorder_->isRecording()) {
        recorder_->stop(); // 收尾落盘，不丢已采集内容
    }
    // 先停回放，再停各真实设备，避免析构过程中还有帧投进来
    if (replay_) {
        replay_->stop();
    }
    // 先停 SDK 采集线程（它还在发帧），再停相机缓冲，避免收尾时收到野帧
    if (infrared_) {
        infrared_->stop();
    }
    if (realSense_) {
        realSense_->stop();
    }
    if (cameraSync_) {
        cameraSync_->stop();
    }
    if (iwrRecorder_ && iwrRecorder_->isRecording()) {
        iwrRecorder_->finish(QJsonObject()); // 已采的内容不丢
    }
    if (iwr_) {
        iwr_->stop();
    }
    if (iwrRdThread_.isRunning()) {
        iwrRdThread_.quit();
        iwrRdThread_.wait();
    }
    if (serialManager_) {
        serialManager_->close();
    }
    if (serialThread_) {
        serialThread_->quit();
        serialThread_->wait();
    }
    if (rdThread_.isRunning()) {
        rdThread_.quit();
        rdThread_.wait();
    }
    if (parseThread_.isRunning()) {
        parseThread_.quit();
        parseThread_.wait();
    }
}

// ---------------------------------------------------------------------------
// 界面
// ---------------------------------------------------------------------------
// 状态标签统一入口：完整文本留作 tooltip，界面上按当前宽度省略成 "…"。
// 这些串在运行时会不断变长（摄像头尤其明显），若按全文算 sizeHint，
// 小屏幕会被一点一点顶宽，最后整行控件跑到屏幕外。
void LiteMainWindow::setStatusText(QLabel *label, const QString &text)
{
    if (!label) {
        return;
    }
    statusTexts_.insert(label, text);
    label->setToolTip(text);
    const int available = label->contentsRect().width() - 2;
    label->setText(available >= 24
                       ? label->fontMetrics().elidedText(text, Qt::ElideRight, available)
                       : text);
}

// 窗口缩放后文本可用宽度变了，重算省略位置；全文仍存在 statusTexts_ 里。
void LiteMainWindow::refreshStatusTexts()
{
    for (auto it = statusTexts_.constBegin(); it != statusTexts_.constEnd(); ++it) {
        QLabel *label = it.key();
        const int available = label->contentsRect().width() - 2;
        label->setText(available >= 24
                           ? label->fontMetrics().elidedText(it.value(), Qt::ElideRight, available)
                           : it.value());
    }
}

void LiteMainWindow::buildUi()
{
    setWindowTitle(QStringLiteral("RadarSystem Lite — RGB / 深度 / 华为雷达 / IWR6843 四路采集"));
    // 四路画面并排后横向变宽、纵向反而更紧。默认尺寸按可用桌面收一下：
    // 125% 缩放的 1080p 桌面上逻辑高度只有 864，写死 940 会顶到屏幕外面。
    const QRect avail = screen() ? screen()->availableGeometry() : QRect(0, 0, 1440, 900);
    // 下限不能再写死 1180/720：1080x720 的屏幕上这两个数本身就已经超出
    // 可用区域（任务栏还要占一条），窗口一启动就有一截在屏幕外。
    // 先按桌面比例取目标尺寸，再用可用区域做硬上限。
    int winW = qMin(1720, qMax(900, int(avail.width() * 0.94)));
    int winH = qMin(1000, qMax(600, int(avail.height() * 0.92)));
    winW = qMin(winW, qMax(320, avail.width() - 8));
    winH = qMin(winH, qMax(240, avail.height() - 8));
    // 现场复现小屏布局：RADAR_UI_SIZE=1015x662（仅覆盖初始尺寸，不改布局）
    const QByteArray sizeOverride = qgetenv("RADAR_UI_SIZE");
    if (!sizeOverride.isEmpty()) {
        const QList<QByteArray> wh = sizeOverride.split('x');
        if (wh.size() == 2) {
            bool okW = false;
            bool okH = false;
            const int tw = wh.at(0).toInt(&okW);
            const int th = wh.at(1).toInt(&okH);
            if (okW && okH && tw >= 320 && th >= 240) {
                winW = tw;
                winH = th;
            }
        }
    }
    resize(winW, winH);

    auto *center = new QWidget(this);
    auto *root = new QVBoxLayout(center);
    root->setContentsMargins(8, 8, 8, 8);
    root->setSpacing(6);

    // 控制区排成两行（每行两个分组），把纵向空间尽量留给下面的四路画面
    auto *ctrlTopRow = new QHBoxLayout();
    ctrlTopRow->setSpacing(6);
    auto *ctrlMidRow = new QHBoxLayout();
    ctrlMidRow->setSpacing(6);

    // ---- 串口 ----
    auto *serialBox = new QGroupBox(QStringLiteral("雷达串口"), center);
    auto *serialRow = new QHBoxLayout(serialBox);
    serialRow->setContentsMargins(8, 6, 8, 6);
    portCombo_ = new QComboBox(serialBox);
    portCombo_->setMinimumWidth(70);
    baudCombo_ = new QComboBox(serialBox);
    baudCombo_->addItems({QStringLiteral("115200"), QStringLiteral("256000"),
                          QStringLiteral("460800"), QStringLiteral("921600")});
    // 官方上位机固定用 256000 打开雷达串口（USB CDC 口会忽略波特率，
    // 但普通串口必须一致），默认对齐官方
    baudCombo_->setCurrentText(QStringLiteral("256000"));
    refreshPortButton_ = new QPushButton(QStringLiteral("刷新"), serialBox);
    connectButton_ = new QPushButton(QStringLiteral("连接"), serialBox);
    disconnectButton_ = new QPushButton(QStringLiteral("断开"), serialBox);
    disconnectButton_->setEnabled(false);
    serialRow->addWidget(new QLabel(QStringLiteral("Port:"), serialBox));
    serialRow->addWidget(portCombo_);
    serialRow->addWidget(new QLabel(QStringLiteral("Baud:"), serialBox));
    serialRow->addWidget(baudCombo_);
    serialRow->addWidget(refreshPortButton_);
    serialRow->addWidget(connectButton_);
    serialRow->addWidget(disconnectButton_);
    serialRow->addStretch(1);
    ctrlTopRow->addWidget(serialBox, 1);

    // ---- 雷达参数配置 ----
    auto *cfgBox = new QGroupBox(QStringLiteral("雷达参数配置"), center);
    auto *cfgCol = new QVBoxLayout(cfgBox);
    cfgCol->setContentsMargins(8, 6, 8, 6);
    cfgCol->setSpacing(4);
    auto *cfgRow = new QHBoxLayout();
    cfgRow->setSpacing(6);
    // 按钮文字压到最短：这五个按钮连同串口那组并排时，文字长度直接决定
    // 顶部行的 minimumSizeHint。以前写全名时该行要 1083 px，1080 宽屏放不下。
    // 完整含义放 tooltip，分组标题已经说明是「雷达参数配置」。
    officialConfigButton_ = new QPushButton(QStringLiteral("一键配置"), cfgBox);
    officialConfigButton_->setToolTip(QStringLiteral("一键雷达配置：按官方完整序列逐条下发（ACK 锁步，含寄存器生效等待）"));
    loadCmdButton_ = new QPushButton(QStringLiteral("加载命令"), cfgBox);
    loadCmdButton_->setToolTip(QStringLiteral("加载命令文件...：从 txt/csv 读取十六进制配置序列"));
    sendCmdButton_ = new QPushButton(QStringLiteral("下发序列"), cfgBox);
    sendCmdButton_->setToolTip(QStringLiteral("下发已加载序列"));
    stopCmdButton_ = new QPushButton(QStringLiteral("暂停"), cfgBox);
    stopCmdButton_->setToolTip(QStringLiteral("暂停雷达推流"));
    continueCmdButton_ = new QPushButton(QStringLiteral("继续"), cfgBox);
    continueCmdButton_->setToolTip(QStringLiteral("继续雷达推流"));
    cfgStatusLabel_ = new QLabel(QStringLiteral("串口: 未连接"), cfgBox);
    cfgStatusLabel_->setStyleSheet(QStringLiteral("color:#555;"));
    cfgStatusLabel_->setSizePolicy(QSizePolicy::Ignored, QSizePolicy::Preferred);
    cfgStatusLabel_->setMinimumWidth(0);
    cfgRow->addWidget(officialConfigButton_);
    cfgRow->addWidget(loadCmdButton_);
    cfgRow->addWidget(sendCmdButton_);
    cfgRow->addWidget(stopCmdButton_);
    cfgRow->addWidget(continueCmdButton_);
    // 状态串独占第二行：按钮右侧只剩几十像素时它会被压成空白，
    // 独占一行则既能显示完整信息，又不会按全文把整行顶宽。
    cfgCol->addLayout(cfgRow);
    cfgCol->addWidget(cfgStatusLabel_);
    ctrlTopRow->addWidget(cfgBox, 1);
    root->addLayout(ctrlTopRow);

    // ---- 摄像头 ----
    auto *camBox = new QGroupBox(QStringLiteral("摄像头"), center);
    auto *camCol = new QVBoxLayout(camBox);
    camCol->setContentsMargins(8, 6, 8, 6);
    camCol->setSpacing(4);
    auto *camRow = new QHBoxLayout();
    camRow->setSpacing(6);
    cameraCombo_ = new QComboBox(camBox);
    cameraCombo_->setMinimumWidth(200);
    cameraRefreshButton_ = new QPushButton(QStringLiteral("刷新"), camBox);
    cameraButton_ = new QPushButton(QStringLiteral("打开摄像头"), camBox);
    cameraStatusLabel_ = new QLabel(QStringLiteral("Cam: 未开启"), camBox);
    cameraStatusLabel_->setStyleSheet(QStringLiteral("color:#555;"));
    // 状态串运行时会变很长（格式/fps/缓冲/对齐/延迟/SDK 计数…），
    // 绝不能让它按全文算 sizeHint 把摄像头这一行顶宽。
    cameraStatusLabel_->setSizePolicy(QSizePolicy::Ignored, QSizePolicy::Preferred);
    cameraStatusLabel_->setMinimumWidth(0);
    camRow->addWidget(new QLabel(QStringLiteral("设备:"), camBox));
    camRow->addWidget(cameraCombo_, 1);
    camRow->addWidget(cameraRefreshButton_);
    camRow->addWidget(cameraButton_);
    // 摄像头状态串最长（格式/fps/缓冲/对齐/延迟/SDK 计数…），
    // 独占第二行才不会被按钮挤成空白，也不会按全文把窗口顶宽。
    camCol->addLayout(camRow);
    camCol->addWidget(cameraStatusLabel_);
    ctrlMidRow->addWidget(camBox, 1);

    // ---- IWR6843（TI + DCA1000）----
    // 与上面的华为雷达是两个独立通道：配置走 CLI 串口、数据走 UDP，
    // 所以能同时采集，互不干扰。RD 图已经挪到下面和另外三路并排，
    // 这个分组只放操作项。
    auto *iwrBox = new QGroupBox(
        QStringLiteral("IWR6843（TI + DCA1000EVM）"), center);
    auto *iwrCol = new QVBoxLayout(iwrBox);
    iwrCol->setContentsMargins(8, 6, 8, 6);
    iwrCol->setSpacing(4);

    auto *iwrRow = new QHBoxLayout();
    iwrRow->setSpacing(6);
    iwrPortCombo_ = new QComboBox(iwrBox);
    iwrPortCombo_->setMinimumWidth(90);
    iwrPortCombo_->setToolTip(QStringLiteral("XDS110 的 Application/User UART（MI_00）才是 mmwDemo CLI 口"));
    iwrRefreshButton_ = new QPushButton(QStringLiteral("刷新"), iwrBox);
    iwrStartButton_ = new QPushButton(QStringLiteral("开始推流"), iwrBox);
    iwrStartButton_->setToolTip(QStringLiteral(
        "下发 config 里的 mmwDemo 配置 → sensorStart → 初始化 DCA1000 → RECORD_START。\n"
        "这一步只让雷达开始出数（RD 谱实时刷新），并不落盘；\n"
        "落盘由下面的「开始采集」统一控制，四路一起起停。"));
    iwrStopButton_ = new QPushButton(QStringLiteral("停止推流"), iwrBox);
    iwrStopButton_->setEnabled(false);
    iwrRow->addWidget(new QLabel(QStringLiteral("CLI:"), iwrBox));
    iwrRow->addWidget(iwrPortCombo_);
    iwrRow->addWidget(iwrRefreshButton_);
    iwrRow->addWidget(iwrStartButton_);
    iwrRow->addWidget(iwrStopButton_);
    iwrRow->addStretch(1);
    iwrCol->addLayout(iwrRow);

    auto *iwrRow2 = new QHBoxLayout();
    iwrRow2->setSpacing(6);
    iwrStatusLabel_ = new QLabel(QStringLiteral("IWR6843: 未启动"), iwrBox);
    iwrStatusLabel_->setStyleSheet(QStringLiteral("color:#555;"));
    iwrStatusLabel_->setTextInteractionFlags(Qt::TextSelectableByMouse);
    // 这一行会随统计变长（fps/丢包/帧/坏帧/峰值/对齐），按文本宽度算最小宽会把
    // 整个中间行顶宽，小窗口下四路画面就被挤出窗口。允许它被压缩（宁可截断），
    // 完整内容看日志或把窗口拉宽。
    iwrStatusLabel_->setSizePolicy(QSizePolicy::Ignored, QSizePolicy::Preferred);
    iwrRow2->addWidget(iwrStatusLabel_, 1);
    iwrCol->addLayout(iwrRow2);

    ctrlMidRow->addWidget(iwrBox, 1);

    // ---- 红外热像（GUIDE mini212 / Mars）----
    // 独立第五路：动态加载 SDK，出 256×192 原始 int16，AGC 伪彩后并排显示。
    auto *irBox = new QGroupBox(QStringLiteral("红外热像（Mars）"), center);
    auto *irCol = new QVBoxLayout(irBox);
    irCol->setContentsMargins(8, 6, 8, 6);
    irCol->setSpacing(4);
    auto *irRow = new QHBoxLayout();
    irRow->setSpacing(6);
    infraredButton_ = new QPushButton(QStringLiteral("打开红外"), irBox);
    infraredButton_->setToolTip(QStringLiteral(
        "加载 GuideUSB2LiveStream.dll → 检测 Mars 模组（VID_04B4&PID_F7F7）→ 开流。\n"
        "出 256×192 int16 RAW，约 31 fps；落盘由「开始采集」统一控制。"));
    irRow->addWidget(infraredButton_);
    irRow->addStretch(1);
    infraredStatusLabel_ = new QLabel(QStringLiteral("IR: 未开启"), irBox);
    infraredStatusLabel_->setStyleSheet(QStringLiteral("color:#555;"));
    infraredStatusLabel_->setSizePolicy(QSizePolicy::Ignored, QSizePolicy::Preferred);
    infraredStatusLabel_->setMinimumWidth(0);
    irCol->addLayout(irRow);
    irCol->addWidget(infraredStatusLabel_);
    ctrlMidRow->addWidget(irBox, 1);
    root->addLayout(ctrlMidRow);

    // ---- 采集 ----
    auto *capBox = new QGroupBox(QStringLiteral("数据采集"), center);
    auto *capRow = new QHBoxLayout(capBox);
    capRow->setContentsMargins(8, 6, 8, 6);
    saveVideoCheck_ = new QCheckBox(QStringLiteral("保存视频"), capBox);
    saveVideoCheck_->setChecked(true);
    saveVideoCheck_->setToolTip(QStringLiteral("video.avi：相机原始分辨率的 MJPEG，帧率 = 相机帧率"));
    saveRadarCheck_ = new QCheckBox(QStringLiteral("保存雷达数据"), capBox);
    saveRadarCheck_->setChecked(true);
    saveRadarCheck_->setToolTip(QStringLiteral("huawei.dat：华为雷达的串口字节，只含完整帧，可回放"));
    saveDepthCheck_ = new QCheckBox(QStringLiteral("保存深度"), capBox);
    saveDepthCheck_->setChecked(true);
    // 只有 RealSense 源才有深度帧；普通 USB 摄像头下灰掉，避免勾了却没文件
    saveDepthCheck_->setEnabled(false);
    saveDepthCheck_->setToolTip(QStringLiteral(
        "仅在选择 RealSense 视频源时可用。保存 uint16 原始深度序列 depth.raw，"
        "只含与其他几路对齐之后的帧（第 i 帧 = sync.csv 第 i 行）；需同时保存视频。"));
    // TI 雷达也由这次「开始采集」统一起停，产物落在同一个会话目录里（ti.bin），
    // 与视频/深度/华为雷达共用一个 t0，这才是四路同步采集。
    iwrSaveCheck_ = new QCheckBox(QStringLiteral("保存 TI 雷达 ADC"), capBox);
    iwrSaveCheck_->setChecked(true);
    iwrSaveCheck_->setToolTip(QStringLiteral(
        "随本次采集一起起停，写进同一个会话目录的 ti.bin，只保留与其他几路对齐"
        "之后的帧（第 i 帧 = sync.csv 第 i 行）。\n"
        "每帧 393,216 B，20 Hz 原始速率约 7.9 MB/s，对齐后按最慢那一路抽稀。\n"
        "需要先在「IWR6843」分组里点「开始推流」。"));
    saveInfraredCheck_ = new QCheckBox(QStringLiteral("保存红外"), capBox);
    saveInfraredCheck_->setToolTip(QStringLiteral(
        "随本次采集一起落盘 infrared.raw：256×192 int16 小端原始 A/D，"
        "每帧 98,304 B，只保留与其他几路对齐之后的帧。\n"
        "需要先在「红外热像」分组点「打开红外」。"));
    speechCheck_ = new QCheckBox(QStringLiteral("语音播报"), capBox);
    speechCheck_->setChecked(true);
    speechCheck_->setToolTip(QStringLiteral("播报「开始采集 / 采集完成」，不念倒计时。\n"
                                            "开启时点下按钮后要等这句念完才真正开录（约 1 秒）"));
    captureSecondsSpin_ = new QSpinBox(capBox);
    captureSecondsSpin_->setRange(1, 3600);
    captureSecondsSpin_->setValue(10);
    captureSecondsSpin_->setSuffix(QStringLiteral(" s"));
    recordButton_ = new QPushButton(QStringLiteral("开始采集"), capBox);
    recordButton_->setMinimumWidth(110);
    recCountdownLabel_ = new QLabel(QStringLiteral("--"), capBox);
    recCountdownLabel_->setStyleSheet(QStringLiteral("font-size:22px; font-weight:bold; color:#2c3e50;"));
    recCountdownLabel_->setMinimumWidth(52);
    recStatusLabel_ = new QLabel(QStringLiteral("REC: idle"), capBox);
    recStatusLabel_->setStyleSheet(QStringLiteral("color:#555;"));
    recStatusLabel_->setSizePolicy(QSizePolicy::Ignored, QSizePolicy::Preferred);
    recStatusLabel_->setMinimumWidth(0);

    capRow->addWidget(saveVideoCheck_);
    capRow->addWidget(saveRadarCheck_);
    capRow->addWidget(saveDepthCheck_);
    capRow->addWidget(iwrSaveCheck_);
    capRow->addWidget(saveInfraredCheck_);
    capRow->addWidget(speechCheck_);
    capRow->addSpacing(10);
    capRow->addWidget(new QLabel(QStringLiteral("时长:"), capBox));
    capRow->addWidget(captureSecondsSpin_);
    capRow->addWidget(recordButton_);
    capRow->addWidget(recCountdownLabel_);
    capRow->addSpacing(6);
    capRow->addWidget(recStatusLabel_, 1);
    root->addWidget(capBox);

    // ---- 显示区：五路画面同一行，等宽正方形（RGB / 深度 / 红外 / 华为 RD / IWR6843 RD）----
    // 五块都由 SquareViewRow 手动摆位，边长相同；画面本身按 KeepAspectRatio 居中
    // 缩放，所以 16:9 的视频在正方形面板里会上下留黑，不会被拉扁。
    auto makeView = [center](const QString &text) {
        auto *label = new QLabel(center);
        label->setAlignment(Qt::AlignCenter);
        label->setStyleSheet(QStringLiteral("background:#101010; color:#888;"));
        label->setText(text);
        // 几何由 SquareViewRow 直接给，这里不要再留最小尺寸，否则小块拉不回去
        label->setMinimumSize(0, 0);
        label->setSizePolicy(QSizePolicy::Ignored, QSizePolicy::Ignored);
        return label;
    };

    videoLabel_ = makeView(QStringLiteral("RGB 视频（等待摄像头）"));
    videoLabel_->setToolTip(QStringLiteral("彩色视频；RealSense 源下与深度图同一时刻"));

    depthLabel_ = makeView(QStringLiteral("深度图（选择 RealSense 视频源）"));
    depthLabel_->setToolTip(QStringLiteral("RealSense Z16 伪彩，近蓝远红"));

    rdMapLabel_ = makeView(QStringLiteral("华为雷达 RD 谱（等待雷达帧）"));
    rdMapLabel_->setToolTip(QStringLiteral("华为雷达的距离-多普勒功率图"));

    iwrRdLabel_ = makeView(QStringLiteral("IWR6843 RD 谱"));
    iwrRdLabel_->setToolTip(QStringLiteral("距离（横）× 多普勒（纵，零速居中），12 通道功率和非相干累加"));

    infraredLabel_ = makeView(QStringLiteral("红外热像（打开红外后显示）"));
    infraredLabel_->setToolTip(QStringLiteral("Mars 热像 256×192，180° 旋转（行倒序+左右翻转）+ 1%/99% AGC 铁红伪彩；镜像方向可用 RADAR_IR_MIRROR=0 切换"));

    auto *viewRow = new SquareViewRow(center);
    viewRow->setViews({
        {QStringLiteral("① RGB 视频"), videoLabel_},
        {QStringLiteral("② 深度图（近蓝远红）"), depthLabel_},
        {QStringLiteral("③ 红外热像"), infraredLabel_},
        {QStringLiteral("④ 华为雷达 RD 谱"), rdMapLabel_},
        {QStringLiteral("⑤ IWR6843 RD 谱"), iwrRdLabel_},
    });
    root->addWidget(viewRow, 1);

    // ---- 状态与日志 ----
    auto *statusRow = new QHBoxLayout();
    rxRateLabel_ = new QLabel(QStringLiteral("RX: 0.000 MB/s"), center);
    frameRateLabel_ = new QLabel(QStringLiteral("帧率: 0.0 帧/秒"), center);
    parserLabel_ = new QLabel(QStringLiteral("解析: 0.00 fps"), center);
    loadDataButton_ = new QPushButton(QStringLiteral("回放采集文件夹..."), center);
    loadDataButton_->setToolTip(QStringLiteral(
        "选择一个采集会话目录，按 sync.csv 的时间轴同步回放已保存的通道：\n"
        "video.avi / depth.raw / huawei.dat / ti.bin / infrared.raw（有哪些放哪些）\n"
        "回放只读文件，不会改写采集数据"));
    statusRow->addWidget(rxRateLabel_);
    statusRow->addSpacing(16);
    statusRow->addWidget(frameRateLabel_);
    statusRow->addSpacing(16);
    statusRow->addWidget(parserLabel_);
    statusRow->addStretch(1);
    statusRow->addWidget(loadDataButton_);
    root->addLayout(statusRow);

    logText_ = new QTextEdit(center);
    logText_->setReadOnly(true);
    logText_->setMinimumHeight(120);
    logText_->setMaximumHeight(180);
    root->addWidget(logText_);

    setCentralWidget(center);

    // 初始文本也走统一入口，保证 tooltip 与后面运行时更新一致
    setStatusText(cfgStatusLabel_, cfgStatusLabel_->text());
    setStatusText(cameraStatusLabel_, cameraStatusLabel_->text());
    setStatusText(recStatusLabel_, recStatusLabel_->text());
    setStatusText(iwrStatusLabel_, iwrStatusLabel_->text());

    // 没有摄像头也要能复现长串：RADAR_UI_FAKE_CAM_TEXT=1 灌一段真实长度的
    // RealSense 状态串，用来核对 1080x720 下是否省略且不撑宽布局
    if (!qgetenv("RADAR_UI_FAKE_CAM_TEXT").isEmpty()) {
        setStatusText(cameraStatusLabel_, diagnosticLongCamText());
    }

    // 现场排查小屏溢出：RADAR_UI_GEOMETRY=1 打印实际/最小尺寸
    if (!qgetenv("RADAR_UI_GEOMETRY").isEmpty()) {
        std::fprintf(stdout, "[UI] actual=%dx%d minimumSizeHint=%dx%d sizeHint=%dx%d\n",
                     width(), height(), minimumSizeHint().width(), minimumSizeHint().height(),
                     sizeHint().width(), sizeHint().height());
        std::fprintf(stdout,
                     "[UI] layout min widths: root=%d top=%d mid=%d cap=%d status=%d view=%d\n",
                     root->minimumSize().width(), ctrlTopRow->minimumSize().width(),
                     ctrlMidRow->minimumSize().width(), capRow->minimumSize().width(),
                     statusRow->minimumSize().width(), viewRow->minimumSizeHint().width());
        std::fflush(stdout);
    }

    // 日志：界面与文件同源（LogManager 一次写入两处）
    connect(&LogManager::instance(), &LogManager::lineWritten, this,
            [this](const QString &category, const QString &text) {
                if (!logText_) {
                    return;
                }
                const QString ts = QDateTime::currentDateTime().toString(QStringLiteral("HH:mm:ss"));
                logText_->append(QStringLiteral("[%1] [%2] %3").arg(ts, category, text));
                if (logText_->document()->blockCount() > 4000) {
                    QTextCursor cursor(logText_->document());
                    cursor.movePosition(QTextCursor::Start);
                    cursor.movePosition(QTextCursor::Down, QTextCursor::KeepAnchor, 800);
                    cursor.removeSelectedText();
                }
            });
}

void LiteMainWindow::buildDataPipeline()
{
    // ---- 解析线程 ----
    parseWorker_ = new ParseWorker();
    parseWorker_->moveToThread(&parseThread_);
    connect(&parseThread_, &QThread::finished, parseWorker_, &QObject::deleteLater);
    connect(parseWorker_, &ParseWorker::parserSpeedUpdated, this, [this](double fps) {
        parserFps_ = fps;
    }, Qt::QueuedConnection);
    connect(parseWorker_, &ParseWorker::parserDiagnostics, this, [this](const QString &text) {
        const QStringList lines = text.split(QLatin1Char('\n'), Qt::SkipEmptyParts);
        for (const QString &line : lines) {
            logMessage(line);
        }
    }, Qt::QueuedConnection);
    connect(parseWorker_, &ParseWorker::parserStatsUpdated, this, [this](const QString &text) {
        logMessage(QStringLiteral("[Parser] 统计 %1").arg(text));
    }, Qt::QueuedConnection);
    // 帧凑不齐就是数据丢失，解析线程不能排在界面后面
    parseThread_.setObjectName(QStringLiteral("radar-parse"));
    parseThread_.start(QThread::HighPriority);

    // ---- 处理线程（只算 RD 谱）----
    // FFTW 的 planner 不能与 execute 并发，计划必须在启线程之前建好
    RdWorker::warmUpFft(RadarProtocol::kDopplerLoops); // 128：多普勒 FFT
    RdWorker::warmUpFft(256);                          // 2×128：距离 FFT（补零到 256）
    rdWorker_ = new RdWorker();
    rdWorker_->moveToThread(&rdThread_);
    connect(&rdThread_, &QThread::finished, rdWorker_, &QObject::deleteLater);
    connect(rdWorker_, &RdWorker::frameProcessed, this, &LiteMainWindow::onFrameProcessed,
            Qt::QueuedConnection);
    // 解析线程 -> RD 线程：直接连，主线程不插在中间。
    // 压缩版原来走「解析线程 -> 主线程 onFrameParsed -> 再 invokeMethod 给 RD 线程」，
    // 白白多一次跨线程投递，而且 UI 卡顿时雷达帧的解析结果会排在界面事件后面。
    connect(parseWorker_, &ParseWorker::frameParsed, rdWorker_, &RdWorker::enqueueFrame,
            Qt::QueuedConnection);
    rdThread_.setObjectName(QStringLiteral("radar-rd"));
    // 同上：华为 RD 也只是显示，不与 UDP 收包抢高优先级。
    rdThread_.start();

    // ---- 采集（自带写线程）----
    recorder_ = new RecordingManager(this);
    connect(recorder_, &RecordingManager::statusChanged, this, &LiteMainWindow::logMessage);    connect(recorder_, &RecordingManager::countdownTick, this, &LiteMainWindow::onCaptureCountdown);
    // 首帧落盘：给出「点击 -> 首帧进文件」的端到端延迟，以及该帧的雷达时间戳。
    // 这是判断"是否立即开始采集"的唯一硬指标——点下按钮只代表打开了录制窗口，
    // 真正写进文件的第一帧取决于下一个雷达帧何时收齐、以及对齐等待多久。
    connect(recorder_, &RecordingManager::firstFrameSaved, this,
            [this](qint64 epochMs, qint64 radarTsMs, bool withVideo) {
                // captureClickMs_ == 0 表示不是走按钮（自测/回放直接开录），
                // 没有"点击时刻"可比，只报各个绝对时刻。
                if (captureClickMs_ <= 0) {
                    logMessage(QStringLiteral("[采集][时序] 首帧落盘 t=%1（雷达帧 t=%2，含视频=%3）")
                                   .arg(epochMs)
                                   .arg(radarTsMs)
                                   .arg(withVideo ? QStringLiteral("是") : QStringLiteral("否")));
                    return;
                }
                const qint64 fromClick = epochMs - captureClickMs_;
                // 雷达帧时间戳 - 点击时刻 = 这一帧的数据是在点击之后多久被主机收齐的。
                // 接近 0 说明点下去立刻就有帧；明显为负说明录的是点击前的帧，为正
                // 则是等了不到一个帧周期（~63 ms）。
                logMessage(QStringLiteral("[采集][时序] 首帧落盘 +%1 ms（该帧雷达时刻相对点击 %2%3 ms，含视频=%4）")
                               .arg(fromClick)
                               .arg(radarTsMs - captureClickMs_ >= 0 ? QStringLiteral("+") : QString())
                               .arg(radarTsMs - captureClickMs_)
                               .arg(withVideo ? QStringLiteral("是") : QStringLiteral("否")));
            });
    connect(recorder_, &RecordingManager::recordingFinished, this,
            [this](const QString &dirPath, int framesSaved, qint64 rawBytes) {
                recordButton_->setText(QStringLiteral("开始采集"));
                setStatusText(recStatusLabel_, QStringLiteral("REC: %1 帧").arg(framesSaved));
                recCountdownLabel_->setText(QStringLiteral("--"));
                recCountdownLabel_->setStyleSheet(
                    QStringLiteral("font-size:22px; font-weight:bold; color:#2c3e50;"));
                logMessage(QStringLiteral("[采集] 完成：%1 帧，原始 %2 MB，目录 %3")
                               .arg(framesSaved)
                               .arg(rawBytes / (1024.0 * 1024.0), 0, 'f', 2)
                               .arg(QDir::toNativeSeparators(dirPath)));
                // 自动到时（倒计时结束）走的也是这里：TI 雷达必须跟着同一次收尾，
                // 否则它会一直写下去，下次采集就对不齐了
                finishIwrSessionRecording(QStringLiteral("auto"));
                // 会话自测的校验放在这里：record-writer 已经 flush 完并对齐单元
                // 落了盘，四路文件与 sync.csv 都写完了，才能逐行核对。
                if (sessionSelfTest_) {
                    verifySessionSelfTest(dirPath);
                }
                if (irSelfTest_) {
                    verifyInfraredSelfTest(dirPath);
                }
                // 收尾耗时：从点「停止」到文件全部关好。自动到时收尾没有点击时刻，
                // 用 0 表示（跳过这条）。
                if (captureStopClickMs_ > 0) {
                    logMessage(QStringLiteral("[采集][时序] 停止收尾完成 +%1 ms（点击→文件关闭）")
                                   .arg(QDateTime::currentMSecsSinceEpoch() - captureStopClickMs_));
                    captureStopClickMs_ = 0;
                }
                // 到时自动收尾播「采集完成」，提前手动停止播「采集已停止」
                if (announcer_) {
                    announcer_->announceStop(!captureStopManual_);
                }
                captureStopManual_ = false;
                setCaptureMode(false);
            });

    // ---- 语音播报（开始 / 结束各一句，不念倒计时）----
    announcer_ = new CountdownAnnouncer(this);
    announcer_->setEnabled(speechCheck_->isChecked());
    connect(announcer_, &CountdownAnnouncer::info, this, &LiteMainWindow::logMessage);
    connect(speechCheck_, &QCheckBox::toggled, this, [this](bool on) {
        if (announcer_) {
            announcer_->setEnabled(on);
        }
        logMessage(QStringLiteral("[播报] 语音播报 %1").arg(on ? QStringLiteral("开启")
                                                              : QStringLiteral("关闭")));
    });
    logMessage(QStringLiteral("[播报] %1").arg(announcer_->statusText()));

    // ---- 摄像头 ----
    cameraSync_ = new CameraSyncController(this);
    connect(cameraSync_, &CameraSyncController::cameraError, this, [this](const QString &text) {
        logMessage(QStringLiteral("[Camera] 错误: %1").arg(text));
        if (cameraSync_ && !cameraSync_->isRunning()) {
            cameraButton_->setText(QStringLiteral("打开摄像头"));
            setStatusText(cameraStatusLabel_, QStringLiteral("Cam: 错误"));
        }
    });
    connect(cameraSync_, &CameraSyncController::cameraInfo, this, &LiteMainWindow::logMessage);
    // 摄像头帧入库后立刻回看待配对的雷达帧：对齐等待队列靠这个信号推进，
    // 不必用固定时间去"猜"摄像头什么时候到
    connect(cameraSync_, &CameraSyncController::frameCaptured,
            this, &LiteMainWindow::flushAligned);
    // 录制期相机帧逐帧进 video.avi（不经过雷达帧），视频帧率 = 相机帧率。
    // RealSense 模式下同一帧还要写深度：两个调用都 emit 到同一个写线程，
    // 先 AVI 后深度，帧号严格对齐。深度数据在 SDK 回调里按 tsMs 暂存，
    // 因为 JPEG 编码在转换线程里是异步的，不能提前写。
    connect(cameraSync_, &CameraSyncController::recordFrameReady, this,
            [this](qint64 tsMs, const QByteArray &jpeg, const QSize &size) {
                if (!recorder_) {
                    return;
                }
                recorder_->onCameraFrame(tsMs, jpeg, size);
                while (!depthQueue_.isEmpty() && depthQueue_.head().rgbTsMs < tsMs) {
                    depthQueue_.dequeue(); // 该 RGB 帧被积压丢掉了，深度也不写
                }
                if (!depthQueue_.isEmpty() && depthQueue_.head().rgbTsMs == tsMs) {
                    const DepthPayload d = depthQueue_.dequeue();
                    recorder_->onDepthFrame(d.rgbTsMs, d.depthTsMs, d.width, d.height,
                                            d.depthScale, d.z16);
                }
            });

    // ---- RealSense（可选视频源）----
    realSense_ = new RealSenseController(this);
    connect(realSense_, &RealSenseController::frameReady,
            this, &LiteMainWindow::onRealSenseFrame);
    connect(realSense_, &RealSenseController::info, this, &LiteMainWindow::logMessage);
    connect(realSense_, &RealSenseController::errorOccurred, this,
            [this](const QString &text) {
                logMessage(QStringLiteral("[Camera] %1").arg(text));
                if (realSenseMode_ && realSense_ && !realSense_->isRunning()) {
                    stopVideoSource();
                    setStatusText(cameraStatusLabel_, QStringLiteral("Cam: RealSense 错误"));
                }
            });
    // 实际生效的档位（可能是自动降速后的）：状态栏和日志都要用真的那个
    connect(realSense_, &RealSenseController::formatChanged, this,
            [this](const QString &text) {
                if (cameraSync_) {
                    cameraSync_->setExternalFormat(text);
                }
                setStatusText(cameraStatusLabel_, QStringLiteral("Cam: %1").arg(text));
                logMessage(QStringLiteral("[Camera] 实际采集档位 %1").arg(text));
            });

    // ---- 红外热像（GUIDE mini212 / Mars，独立第五路）----
    // 帧在采集线程里已做好 AGC + 伪彩；这里只上屏 + 转发原始 int16 给写线程。
    infrared_ = new IrCameraController(this);
    connect(infrared_, &IrCameraController::frameReady,
            this, [this](const IrFrame &f) {
                ++infraredFrames_;
                lastInfraredImage_ = f.image;
                if (!lastInfraredImage_.isNull() && infraredLabel_) {
                    const QPixmap pm = QPixmap::fromImage(lastInfraredImage_)
                                           .scaled(infraredLabel_->size(),
                                                   Qt::KeepAspectRatio,
                                                   Qt::SmoothTransformation);
                    infraredLabel_->setPixmap(pm);
                }
                if (recorder_) {
                    recorder_->onInfraredFrame(f.tsMs, f.raw, f.width, f.height);
                }
            });
    connect(infrared_, &IrCameraController::info, this, &LiteMainWindow::logMessage);
    connect(infrared_, &IrCameraController::errorOccurred, this, [this](const QString &text) {
        logMessage(text);
        if (infrared_ && !infrared_->isRunning()) {
            infraredButton_->setText(QStringLiteral("打开红外"));
            setStatusText(infraredStatusLabel_, QStringLiteral("IR: 错误"));
        }
    });

    alignTimer_.setInterval(kAlignTickMs);
    connect(&alignTimer_, &QTimer::timeout, this, &LiteMainWindow::flushAligned);
}

// ---------------------------------------------------------------------------
// 串口
// ---------------------------------------------------------------------------
void LiteMainWindow::refreshPorts()
{
    const QString previous = portCombo_->currentText();
    portCombo_->clear();
    for (const QSerialPortInfo &info : QSerialPortInfo::availablePorts()) {
        portCombo_->addItem(info.portName());
    }
    const int idx = portCombo_->findText(previous);
    if (idx >= 0) {
        portCombo_->setCurrentIndex(idx);
    }
    logMessage(QStringLiteral("[Serial] 刷新端口：%1 个").arg(portCombo_->count()));
}

void LiteMainWindow::onConnectClicked()
{
    if (portCombo_->currentText().isEmpty()) {
        QMessageBox::warning(this, QStringLiteral("No Port"), QStringLiteral("请先选择一个串口。"));
        return;
    }
    QString err;
    if (!serialManager_->open(portCombo_->currentText(), baudCombo_->currentText().toInt(), &err)) {
        QMessageBox::critical(this, QStringLiteral("Open Failed"), err);
        return;
    }
    logMessage(QStringLiteral("[Serial] 已打开 %1 @ %2")
                   .arg(portCombo_->currentText(), baudCombo_->currentText()));
    huaweiRdActive_ = true;
    setStatusText(cfgStatusLabel_, QStringLiteral("串口: %1 @ %2")
                                 .arg(portCombo_->currentText(), baudCombo_->currentText()));
    // 换了雷达/换了配置，之前缓冲里的半帧一律作废
    QMetaObject::invokeMethod(parseWorker_, "resetParser", Qt::QueuedConnection);
}

void LiteMainWindow::onDisconnectClicked()
{
    commandSequencer_.abort();
    setSerialLowLatency(false);
    // 异步关闭：QSerialPort::close() 在 USB CDC 口上要等驱动收尾，不能让
    // 「断开」把 UI 线程一起拖住。关完由 stateChanged(false) 更新按钮。
    serialManager_->closeAsync();
    // RD 不再停留在断流前的最后一帧
    clearHuaweiRd();
    logMessage(QStringLiteral("[Serial] 已关闭"));
}

void LiteMainWindow::onSerialData(const QByteArray &data)
{
    // 只做统计：落盘那条路已经在串口线程里直接交给写线程了（见构造函数），
    // 主线程不再经手原始字节，界面卡顿也不会让采集时间轴抖。
    rxBytesThisSecond_ += data.size();
    // 先让命令序列挑走 ACK 帧；数据帧（ICLH）不会被识别为响应
    commandSequencer_.onBytesReceived(data);
}

void LiteMainWindow::setSerialLowLatency(bool on)
{
    if (serialLowLatency_ == on) {
        return;
    }
    serialLowLatency_ = on;
    if (serialManager_) {
        serialManager_->setLowLatency(on);
    }
}

// ---------------------------------------------------------------------------
// 雷达配置
// ---------------------------------------------------------------------------
bool LiteMainWindow::loadCommandFile(const QString &filePath)
{
    QFile file(filePath);
    if (!file.open(QIODevice::ReadOnly | QIODevice::Text)) {
        QMessageBox::critical(this, QStringLiteral("Open File Failed"), file.errorString());
        return false;
    }

    pendingCommands_.clear();
    commandSequencer_.abort();
    setSerialLowLatency(false);

    int frameCount = 0;
    int textCount = 0;
    int delayCount = 0;
    int pendingDelayMs = 0;
    while (!file.atEnd()) {
        QString line = QString::fromUtf8(file.readLine()).trimmed();
        if (line.isEmpty()) {
            continue;
        }
        // #delay <ms>：下一条命令发送前等待（官方流程里校准寄存器写完后有 ~125 ms
        // 的生效等待，其余命令 0-1 ms 连发）
        if (line.startsWith(QStringLiteral("#delay"))) {
            bool okNum = false;
            const int ms = line.mid(6).trimmed().toInt(&okNum);
            if (okNum && ms >= 0) {
                pendingDelayMs = ms;
                ++delayCount;
            }
            continue;
        }
        if (line.startsWith('#')) {
            continue;
        }
        const int commentPos = line.indexOf('#');
        if (commentPos >= 0) {
            line = line.left(commentPos).trimmed();
            if (line.isEmpty()) {
                continue;
            }
        }

        QString hexCandidate = line;
        hexCandidate.remove(QRegularExpression(QStringLiteral("0[xX]")));
        hexCandidate.remove(QRegularExpression(QStringLiteral("[\\s,;:_-]")));
        static const QRegularExpression hexLine(QStringLiteral("^[0-9A-Fa-f]+$"));

        QByteArray raw;
        if (!hexCandidate.isEmpty() && (hexCandidate.size() % 2) == 0
            && hexLine.match(hexCandidate).hasMatch()) {
            raw = QByteArray::fromHex(hexCandidate.toUtf8());
        } else {
            raw = line.toUtf8();
            if (!raw.endsWith('\n')) {
                raw.append('\n');
            }
            ++textCount;
        }

        CommandSequencer::Item cmd;
        cmd.bytes = raw;
        cmd.label = describeCommandFrame(raw);
        cmd.expectAck = isRadarCommandFrame(raw);
        cmd.preDelayMs = pendingDelayMs;
        pendingDelayMs = 0;
        if (cmd.expectAck) {
            ++frameCount;
        }
        pendingCommands_.append(cmd);
    }

    logMessage(QStringLiteral("[CFG] 命令加载完成（%1），共 %2 条（命令帧 %3，文本 %4，延时标注 %5 处）")
                   .arg(QDir::toNativeSeparators(filePath))
                   .arg(pendingCommands_.size())
                   .arg(frameCount)
                   .arg(textCount)
                   .arg(delayCount));
    return true;
}

void LiteMainWindow::startOfficialConfig()
{
    if (!serialManager_->isOpen()) {
        QMessageBox::warning(this, QStringLiteral("Serial Not Open"),
                             QStringLiteral("请先打开串口，再执行一键配置。"));
        return;
    }

    // commond_official.txt 由官方上位机日志逐帧提取（含 #delay 时序标注），
    // 随包放在根目录（发布包里主程序在 bin/ 下，靠 RADAR_APP_ROOT 回到包根）
    const QString exeDir = AppPaths::rootDir();
    const QStringList candidates = {
        QDir(exeDir).filePath(QStringLiteral("commond_official.txt")),
        QDir(exeDir).filePath(QStringLiteral("commond/commond_official.txt")),
        // 兼容"主程序与配置同目录"的旧布局
        QDir(QCoreApplication::applicationDirPath()).filePath(QStringLiteral("commond_official.txt"))
    };
    QString path;
    for (const QString &candidate : candidates) {
        if (QFile::exists(candidate)) {
            path = candidate;
            break;
        }
    }
    if (path.isEmpty()) {
        QMessageBox::critical(this, QStringLiteral("Config File Missing"),
                              QStringLiteral("未找到 commond_official.txt（官方完整配置序列），"
                                             "请把它放到程序目录后重试。"));
        return;
    }

    if (!loadCommandFile(path)) {
        return;
    }
    logMessage(QStringLiteral("[CFG] 一键配置：使用官方完整序列（命令模式 -> 芯片/接口初始化 -> "
                              "通道/设备信息 -> 环境寄存器 -> 校准寄存器(含 125ms 生效等待) -> "
                              "停止/配置寄存器 -> 数据传输启动）"));
    commandSequencer_.start(pendingCommands_);
}

void LiteMainWindow::loadCommandsFromFile()
{
    const QString filePath = QFileDialog::getOpenFileName(
        this, QStringLiteral("选择命令文件"), QString(), QStringLiteral("Text File (*.txt)"));
    if (filePath.isEmpty()) {
        return;
    }
    loadCommandFile(filePath);
}

void LiteMainWindow::sendPendingCommands()
{
    if (!serialManager_->isOpen()) {
        QMessageBox::warning(this, QStringLiteral("Serial Not Open"),
                             QStringLiteral("请先打开串口再下发配置。"));
        return;
    }
    if (pendingCommands_.isEmpty()) {
        QMessageBox::information(this, QStringLiteral("No Commands"),
                                 QStringLiteral("请先点「一键雷达配置」或加载命令文件。"));
        return;
    }
    commandSequencer_.start(pendingCommands_);
}

void LiteMainWindow::stopRadar()
{
    if (!serialManager_->isOpen()) {
        QMessageBox::warning(this, QStringLiteral("Serial Not Open"),
                             QStringLiteral("请先打开串口再操作。"));
        return;
    }
    // 单条也走锁步序列：官方日志里 OpenCmdMode 第一次经常被数据流冲掉，
    // 盲发会以为已经停下，实际雷达还在推流
    CommandSequencer::Item item;
    item.bytes = QByteArray::fromHex("FD FC FB FA 04 00 FF 00 02 00 04 03 02 01");
    item.label = QStringLiteral("OpenCmdMode (暂停推流)");
    item.expectAck = true;
    pendingCommands_.clear();
    pendingCommands_.append(item);
    commandSequencer_.start(pendingCommands_);
    logMessage(QStringLiteral("[CFG] 暂停雷达：切到命令模式（推流停止）"));
}

void LiteMainWindow::continueRadar()
{
    if (!serialManager_->isOpen()) {
        QMessageBox::warning(this, QStringLiteral("Serial Not Open"),
                             QStringLiteral("请先打开串口再操作。"));
        return;
    }
    CommandSequencer::Item item;
    item.bytes = QByteArray::fromHex("FD FC FB FA 02 00 FE 00 04 03 02 01");
    item.label = QStringLiteral("CloseCmdMode (继续推流)");
    item.expectAck = true;
    pendingCommands_.clear();
    pendingCommands_.append(item);
    commandSequencer_.start(pendingCommands_);
    logMessage(QStringLiteral("[CFG] 继续雷达：退出命令模式（恢复推流）"));
}

// ---------------------------------------------------------------------------
// 回放（无雷达时验证解析/显示链路）
// ---------------------------------------------------------------------------
void LiteMainWindow::loadDataFile()
{
    if (replay_ && replay_->isPlaying()) {
        replay_->stop();
        return;  // 按钮文字在 onReplayStopped() 里恢复
    }
    if (dataFeedTimer_.isActive()) {
        // 兼容旧的单文件自测回放：那个由命令行自测启动，不从按钮进
        dataFeedTimer_.stop();
        clearHuaweiRd();
        loadDataButton_->setText(QStringLiteral("回放采集文件夹..."));
        logMessage(QStringLiteral("[回放] 已停止"));
        return;
    }

    const QString dir = QFileDialog::getExistingDirectory(
        this, QStringLiteral("选择采集文件夹"), QString(),
        QFileDialog::ShowDirsOnly | QFileDialog::DontResolveSymlinks);
    if (dir.isEmpty()) {
        return;
    }

    QString err;
    if (!replay_->load(dir, &err)) {
        QMessageBox::warning(this, QStringLiteral("无法回放"), err);
        return;
    }
    const auto &s = replay_->summary();
    if (s.frames <= 0 || s.disabled.size() == 5) {
        QMessageBox::warning(this, QStringLiteral("无法回放"),
                             QStringLiteral("目录里没有可回放的对齐帧：%1")
                                 .arg(QDir::toNativeSeparators(s.dir)));
        return;
    }

    // 回放期间不碰真实设备：否则真机数据会混进回放画面
    if (serialManager_ && serialManager_->isOpen()) {
        serialManager_->close();
        logMessage(QStringLiteral("[回放] 已断开串口"));
    }
    if (iwr_ && iwr_->isRunning()) {
        iwr_->stop();
        logMessage(QStringLiteral("[回放] 已停止 TI 实时接收"));
    }
    if (cameraSync_ && cameraSync_->isRunning()) {
        stopVideoSource();
        logMessage(QStringLiteral("[回放] 已关闭相机"));
    }
    if (infrared_ && infrared_->isRunning()) {
        infrared_->stop();
        logMessage(QStringLiteral("[回放] 已关闭红外（逻辑关闭，会话保留）"));
    }

    // 清掉上一次采集/回放留下的画面，避免误认为是本目录的数据
    clearHuaweiRd();
    lastIwrRdImage_ = QImage();
    if (iwrRdLabel_) {
        iwrRdLabel_->setPixmap(QPixmap());
        iwrRdLabel_->setText(QStringLiteral("IWR6843 RD 谱"));
    }
    lastCamImage_ = QImage();
    if (videoLabel_) {
        videoLabel_->setPixmap(QPixmap());
        videoLabel_->setText(QStringLiteral("RGB 视频"));
    }
    lastDepthImage_ = QImage();
    if (depthLabel_) {
        depthLabel_->setPixmap(QPixmap());
        depthLabel_->setText(QStringLiteral("深度图（近蓝远红）"));
    }
    lastInfraredImage_ = QImage();
    if (infraredLabel_) {
        infraredLabel_->setPixmap(QPixmap());
        infraredLabel_->setText(QStringLiteral("红外热像"));
    }

    huaweiRdActive_ = true;
    QMetaObject::invokeMethod(parseWorker_, "resetParser", Qt::QueuedConnection);
    // TI 不走 UDP，直接把整帧 ADC 喂给 RD worker；波形参数仍取本机配置
    Iwr6843Params params;
    QString paramsErr;
    if (!parseIwr6843Config(iwrConfigPath_, &params, &paramsErr)) {
        logMessage(QStringLiteral("[回放] TI 配置读取失败（%1），用默认波形参数")
                       .arg(paramsErr));
    }
    QMetaObject::invokeMethod(iwrRdWorker_, [w = iwrRdWorker_, params]() {
        w->setParams(params);
    }, Qt::QueuedConnection);

    QStringList on;
    if (s.huawei.enabled) on << QStringLiteral("华为");
    if (s.ti.enabled) on << QStringLiteral("TI");
    if (s.video.enabled) on << QStringLiteral("视频");
    if (s.depth.enabled) on << QStringLiteral("深度");
    if (s.infrared.enabled) on << QStringLiteral("红外");
    logMessage(QStringLiteral("[回放] %1（%2 帧，%3 ms，基准 %4）")
                   .arg(QDir::toNativeSeparators(s.dir)).arg(s.frames)
                   .arg(s.durationMs).arg(s.refModality));
    logMessage(QStringLiteral("[回放] 启用：%1；未启用：%2")
                   .arg(on.join(QStringLiteral("、")))
                   .arg(s.disabled.isEmpty() ? QStringLiteral("无")
                                             : s.disabled.join(QStringLiteral("、"))));

    replay_->start();
    lastReplayUiMs_ = 0;
    loadDataButton_->setText(QStringLiteral("停止回放"));
}

void LiteMainWindow::onReplayHuawei(const QByteArray &bytes, qint64 tsMs)
{
    Q_UNUSED(tsMs)
    huaweiRdActive_ = true;
    // 与旧的 dat 回放走同一条解析链路；不喂 recorder（回放不产生新采集）
    QMetaObject::invokeMethod(parseWorker_, "enqueueData", Qt::QueuedConnection,
                              Q_ARG(QByteArray, bytes),
                              Q_ARG(QVector<ArrivalMark>, QVector<ArrivalMark>()));
}

void LiteMainWindow::onReplayTi(const QByteArray &adc, qint64 tsMs)
{
    QMetaObject::invokeMethod(iwrRdWorker_, [w = iwrRdWorker_, adc, tsMs]() {
        w->enqueueFrame(adc, tsMs, false);
    }, Qt::QueuedConnection);
}

void LiteMainWindow::onReplayVideo(const QImage &image, qint64 tsMs)
{
    lastCamImage_ = image;
    lastPaintedCamTsMs_ = tsMs;
    paintVideo();
}

void LiteMainWindow::onReplayDepth(const QImage &image, qint64 tsMs)
{
    lastDepthImage_ = image;
    lastDepthTsMs_ = tsMs;
    lastPaintedDepthTsMs_ = tsMs;
    paintDepth();
    // 取证：回放首帧深度伪彩存 PNG（设 REPLAY_DEPTH_DUMP=<路径> 才生效），
    // 可与采集端的 colorizeDepthPreview 输出逐像素比对，验证两链路观感一致。
    if (replaySelfTest_ && !replayDepthDumped_) {
        const QByteArray dumpPath = qgetenv("REPLAY_DEPTH_DUMP");
        if (!dumpPath.isEmpty()) {
            replayDepthDumped_ = true;
            const bool ok = image.save(QString::fromLocal8Bit(dumpPath), "PNG");
            std::printf("REPLAY-SELFTEST: 深度首帧导出 %s %s\n",
                        dumpPath.constData(), ok ? "OK" : "失败");
            std::fflush(stdout);
        }
    }
}

void LiteMainWindow::onReplayInfrared(const QImage &image, qint64 tsMs)
{
    Q_UNUSED(tsMs)
    ++infraredFrames_;
    lastInfraredImage_ = image;
    if (!lastInfraredImage_.isNull() && infraredLabel_) {
        infraredLabel_->setPixmap(QPixmap::fromImage(lastInfraredImage_)
                                      .scaled(infraredLabel_->size(), Qt::KeepAspectRatio,
                                              Qt::SmoothTransformation));
    }
}

void LiteMainWindow::onReplayProgress(int frame, int total)
{
    const qint64 now = QDateTime::currentMSecsSinceEpoch();
    if (now - lastReplayUiMs_ < 500) {
        return;
    }
    lastReplayUiMs_ = now;
    loadDataButton_->setText(QStringLiteral("停止回放 %1/%2").arg(frame).arg(total));
}

void LiteMainWindow::onReplayStopped()
{
    loadDataButton_->setText(QStringLiteral("回放采集文件夹..."));
    logMessage(QStringLiteral("[回放] 已停止"));
}

void LiteMainWindow::startFolderReplaySelfTest(const QString &dirPath, int seconds)
{
    replaySelfTest_ = true;
    replayDepthDumped_ = false;
    replaySelfTestSeconds_ = seconds;
    QString err;
    if (!replay_->load(dirPath, &err)) {
        std::printf("REPLAY-SELFTEST: FAIL %s\n", qPrintable(err));
        std::fflush(stdout);
        QCoreApplication::quit();
        return;
    }
    const auto &s = replay_->summary();
    std::printf("REPLAY-SELFTEST: 目录=%s 帧=%d 时长=%lld ms 基准=%s\n",
                qPrintable(s.dir), s.frames, static_cast<long long>(s.durationMs),
                qPrintable(s.refModality));
    std::printf("REPLAY-SELFTEST: 启用 huawei=%d ti=%d video=%d depth=%d ir=%d\n",
                int(s.huawei.enabled), int(s.ti.enabled), int(s.video.enabled),
                int(s.depth.enabled), int(s.infrared.enabled));
    for (const QString &note : s.notes) {
        std::printf("REPLAY-SELFTEST: 排除 %s\n", qPrintable(note));
    }
    std::fflush(stdout);

    huaweiRdActive_ = true;
    Iwr6843Params params;
    QString paramsErr;
    parseIwr6843Config(iwrConfigPath_, &params, &paramsErr);
    QMetaObject::invokeMethod(iwrRdWorker_, [w = iwrRdWorker_, params]() {
        w->setParams(params);
    }, Qt::QueuedConnection);

    replaySelfTestStartMs_ = QDateTime::currentMSecsSinceEpoch();
    replay_->start();
    replaySelfTestTimer_.start(100);
}

void LiteMainWindow::feedLoadedData()
{
    if (loadedData_.isEmpty()) {
        dataFeedTimer_.stop();
        return;
    }
    constexpr int kChunk = 200 * 1024;
    const int remaining = int(loadedData_.size() - loadPos_);
    if (remaining <= 0) {
        // 循环回放，方便持续观察
        loadPos_ = 0;
        QMetaObject::invokeMethod(parseWorker_, "resetParser", Qt::QueuedConnection);
        return;
    }
    const int sendSize = qMin(kChunk, remaining);
    const QByteArray chunk = loadedData_.mid(int(loadPos_), sendSize);
    loadPos_ += sendSize;
    // 回放没有串口到达时刻：传空标记，由解析线程按投递这一刻补戳
    QMetaObject::invokeMethod(parseWorker_, "enqueueData", Qt::QueuedConnection,
                              Q_ARG(QByteArray, chunk),
                              Q_ARG(QVector<ArrivalMark>, QVector<ArrivalMark>()));
    // 自测：同一批字节也当串口数据喂给采集器，覆盖 huawei.dat 落盘路径
    if (selfTest_ && recorder_ && recorder_->isRecording()) {
        recorder_->onRawSerial(chunk);
        selfTestRawBytes_ += chunk.size();
    }
}

// ---------------------------------------------------------------------------
// 自测：无雷达/摄像头时验证「回放 -> 解析 -> RD 谱 -> 采集落盘」整条链路
// ---------------------------------------------------------------------------
void LiteMainWindow::startSelfTest(const QString &datPath, int captureSeconds)
{
    QFile file(datPath);
    if (!file.open(QIODevice::ReadOnly)) {
        std::printf("SELFTEST: 无法打开 %s\n", datPath.toLocal8Bit().constData());
        QCoreApplication::exit(2);
        return;
    }
    loadedData_ = file.readAll();
    file.close();
    if (loadedData_.isEmpty()) {
        std::printf("SELFTEST: 文件为空\n");
        QCoreApplication::exit(2);
        return;
    }

    selfTest_ = true;
    selfTestRawBytes_ = 0;
    loadPos_ = 0;
    huaweiRdActive_ = true; // 自测回放也要画华为 RD
    QMetaObject::invokeMethod(parseWorker_, "resetParser", Qt::QueuedConnection);
    // 20 ms 一批 200 KB ≈ 10 MB/s，与真机推流速率同量级
    dataFeedTimer_.start(20);
    std::printf("SELFTEST: 回放 %s（%.1f MB），%d 秒后开始采集\n",
                datPath.toLocal8Bit().constData(),
                double(loadedData_.size()) / 1048576.0, 2);
    std::fflush(stdout);

    QTimer::singleShot(2000, this, [this, captureSeconds]() {
        connect(recorder_, &RecordingManager::recordingFinished, this,
                [this](const QString &dirPath, int framesSaved, qint64 rawBytes) {
                    const QDir d(dirPath);
                    const QFileInfo rawInfo(d.filePath(QStringLiteral("huawei.dat")));
                    const bool hasSync = QFileInfo::exists(d.filePath(QStringLiteral("sync.csv")));
                    const bool hasAvi = QFileInfo::exists(d.filePath(QStringLiteral("video.avi")));
                    const bool hasPoints =
                        QFileInfo::exists(d.filePath(QStringLiteral("points.jsonl")));
                    // 现在没有逐模态时间戳表了：行数改由 sync.csv 给（每个对齐单元一行，
                    // 本次只启用华为一路，所以对齐单元数 == huawei.dat 的完整帧数）
                    int csvRows = 0;
                    QFile csv(d.filePath(QStringLiteral("sync.csv")));
                    if (csv.open(QIODevice::ReadOnly | QIODevice::Text)) {
                        csvRows = int(csv.readAll().count('\n')) - 1; // 减表头
                        csv.close();
                    }

                    // 本次只勾「雷达数据」：应当只有 huawei.dat + sync.csv。
                    // 采集目录不再写任何说明文件，全部改从数据文件本身核对：
                    // 帧长由文件大小 / 帧数推得，逐帧起点必须是 ICLH。
                    bool startsAtFrame = false, everyFrameIclh = csvRows > 0;
                    const qint64 frameBytes = csvRows > 0 ? rawInfo.size() / csvRows : 0;
                    QFile rawFile(rawInfo.filePath());
                    if (rawFile.open(QIODevice::ReadOnly)) {
                        startsAtFrame = rawFile.read(4) == QByteArrayLiteral("ICLH");
                        for (int i = 0; i < csvRows && everyFrameIclh && frameBytes > 0; ++i) {
                            if (!rawFile.seek(qint64(i) * frameBytes)
                                || rawFile.read(4) != QByteArrayLiteral("ICLH")) {
                                everyFrameIclh = false;
                            }
                        }
                        rawFile.close();
                    }
                    // 说明文件一个都不该出现
                    const char *docs[] = {"metadata.json", "session.json", "ti_metadata.json",
                                          "video_timestamps.csv", "depth_timestamps.csv",
                                          "huawei_timestamps.csv", "ti_timestamps.csv",
                          "infrared_timestamps.csv"};
                    bool noDocs = true;
                    for (const char *name : docs) {
                        noDocs = noDocs && !QFileInfo::exists(d.filePath(QString::fromLatin1(name)));
                    }
                    const qint64 trimmed = selfTestRawBytes_ - rawInfo.size();
                    const bool rawOk = startsAtFrame && everyFrameIclh && frameBytes > 0
                                       && frameBytes * csvRows == rawInfo.size()
                                       && rawInfo.size() < selfTestRawBytes_;
                    const bool ok = framesSaved > 0 && rawInfo.exists() && !hasAvi && !hasPoints
                                    && csvRows == framesSaved && rawOk && noDocs
                                    && !lastRdImage_.isNull()
                                    && lastRdImage_.width() == 128 && lastRdImage_.height() == 128;

                    std::printf("SELFTEST: 帧数=%d  sync.csv=%d 行  raw=%lld B（喂入 %lld B，"
                                "剔除 %lld B / 每帧 %lld B / 写出 %d 帧）\n",
                                framesSaved, csvRows, (long long)rawInfo.size(),
                                (long long)selfTestRawBytes_, (long long)trimmed,
                                (long long)frameBytes, framesSaved);
                    std::printf("SELFTEST: 产物 raw=%d sync=%d avi=%d points=%d 无说明文件=%d  "
                                "RD谱=%dx%d\n",
                                rawInfo.exists() ? 1 : 0, hasSync ? 1 : 0, hasAvi ? 1 : 0,
                                hasPoints ? 1 : 0, noDocs ? 1 : 0,
                                lastRdImage_.width(), lastRdImage_.height());
                    std::printf("SELFTEST: %s\n", ok ? "PASS" : "FAIL");
                    std::fflush(stdout);
                    QCoreApplication::exit(ok ? 0 : 1);
                });

        RecordSaveOptions opt;
        opt.savePoints = false;
        opt.saveVideo = false;
        opt.saveRadar = true;
        recorder_->setTiParams(tiParamsIfJoining());
        if (!recorder_->start(captureSeconds, QStringList{QStringLiteral("selftest")}, opt)) {
            std::printf("SELFTEST: 采集启动失败\n");
            std::fflush(stdout);
            QCoreApplication::exit(3);
            return;
        }
        setCaptureMode(true);
        recordButton_->setText(QStringLiteral("停止采集"));
        setStatusText(recStatusLabel_, QStringLiteral("REC: selftest"));

        // 采集跑起来后截一张界面图，方便无人值守时确认布局与内容
        QTimer::singleShot(1200, this, [this]() {
            // 布局验证模式：截图前再灌一次长串，避免采集流程把它重置掉
            if (!qgetenv("RADAR_UI_FAKE_CAM_TEXT").isEmpty()) {
                setStatusText(cameraStatusLabel_, diagnosticLongCamText());
            }
            const QString path = AppPaths::rootDir() + QStringLiteral("/selftest_ui.png");
            if (grab().save(path)) {
                std::printf("SELFTEST: 界面截图 %s\n", path.toLocal8Bit().constData());
                std::fflush(stdout);
            }
        });
    });
}

// ---------------------------------------------------------------------------
// 多模态在线对齐自测（--align-selftest <dat> <秒>）
//
// 前面三个自测各测一路/一对：华为回放、RS 双流、TI 只听。这个把它们塞进
// 同一个会话窗口：RS 的 video+depth 真机出帧、华为 dat 按真机速率回放、
// TI 收 UDP 回放（tools/replay_dca.py），四路同时进 SessionAligner。
// 收尾后核对「只写对齐帧」最关键的一条账：四个数据文件的帧数必须严格相等，
// 且第 i 帧就是 sync.csv 第 i 行，误差能被逐行回算。
// ---------------------------------------------------------------------------
void LiteMainWindow::startAlignSelfTest(const QString &datPath, int captureSeconds)
{
    // 本函数在 app.exec() 之前被调用，直接 exit() 不会生效；错误退出排到事件循环里。
    auto earlyExit = [](int code) {
        QTimer::singleShot(0, [code]() { QCoreApplication::exit(code); });
    };
    QFile file(datPath);
    if (!file.open(QIODevice::ReadOnly)) {
        std::printf("ALIGN-SELFTEST: 无法打开 %s\n", datPath.toLocal8Bit().constData());
        std::fflush(stdout);
        earlyExit(2);
        return;
    }
    loadedData_ = file.readAll();
    file.close();
    if (loadedData_.isEmpty()) {
        std::printf("ALIGN-SELFTEST: 文件为空\n");
        std::fflush(stdout);
        earlyExit(2);
        return;
    }

    selfTest_ = true;       // 复用回放喂数路径（把华为字节也投给 recorder）
    alignSelfTest_ = true;  // 收尾走多模态校验，不走单路华为校验
    selfTestRawBytes_ = 0;
    loadPos_ = 0;
    headless_ = true;
    huaweiRdActive_ = true; // 四路联合自测也要画华为 RD
    QMetaObject::invokeMethod(parseWorker_, "resetParser", Qt::QueuedConnection);
    dataFeedTimer_.start(20);

    const int rsIndex = cameraCombo_->findData(QStringLiteral("realsense"));
    if (rsIndex < 0 || !startRealSense()) {
        std::printf("ALIGN-SELFTEST: RealSense 不可用（%s）\n",
                    RealSenseController::sdkStatusText().toLocal8Bit().constData());
        std::fflush(stdout);
        earlyExit(2);
        return;
    }

    // TI 只听：接 tools/replay_dca.py 的 UDP 流；没有推流就只跑 video+depth+华为。
    if (!iwr_ || !iwr_->isRunning()) {
        Iwr6843Params params;
        QString err;
        if (parseIwr6843Config(iwrConfigPath_, &params, &err)) {
            QMetaObject::invokeMethod(
                iwrRdWorker_, [w = iwrRdWorker_, params]() { w->setParams(params); },
                Qt::QueuedConnection);
            if (!iwr_->startListenOnly(iwrConfigPath_, QStringLiteral("192.168.33.30"), &err)) {
                std::printf("ALIGN-SELFTEST: TI 只听启动失败（%s），本次不带 TI\n",
                            err.toLocal8Bit().constData());
            }
        }
    }
    std::printf("ALIGN-SELFTEST: 回放 %s（%.1f MB）+ RealSense 双流 + TI 只听，"
                "2 秒后录制 %d 秒\n",
                datPath.toLocal8Bit().constData(),
                double(loadedData_.size()) / 1048576.0, captureSeconds);
    std::fflush(stdout);

    QTimer::singleShot(2000, this, [this, captureSeconds]() {
        connect(recorder_, &RecordingManager::recordingFinished, this,
                [this](const QString &dirPath, int, qint64) {
                    verifyAlignSelfTest(dirPath);
                });
        RecordSaveOptions opt;
        opt.savePoints = false;
        opt.saveVideo = true;
        opt.saveDepth = true;
        opt.saveRadar = true;
        recorder_->setTiParams(tiParamsIfJoining());
        if (!recorder_->start(captureSeconds, QStringList{QStringLiteral("align-selftest")},
                              opt)) {
            std::printf("ALIGN-SELFTEST: 采集启动失败\n");
            std::fflush(stdout);
            QCoreApplication::exit(3);
            return;
        }
        setCaptureMode(true);
        setStatusText(recStatusLabel_, QStringLiteral("REC: align-selftest"));
        startIwrSessionRecording();
        std::printf("ALIGN-SELFTEST: 会话已开 %d 秒，目录 %s\n", captureSeconds,
                    recorder_->dirPath().toLocal8Bit().constData());
        std::fflush(stdout);
    });
}

void LiteMainWindow::verifyAlignSelfTest(const QString &sessionDir)
{
    alignSelfTest_ = false;
    const QDir d(sessionDir);
    const qint64 t0 = recorder_ ? recorder_->windowStartMs() : 0;

    bool ok = true;
    auto check = [&ok](bool cond, const char *what) {
        std::printf("  [%s] %s\n", cond ? " ok " : "FAIL", what);
        std::fflush(stdout);
        if (!cond) {
            ok = false;
        }
    };
    std::printf("ALIGN-SELFTEST: 核对 %s\n", sessionDir.toLocal8Bit().constData());

    // 采集目录只留数据文件 + sync.csv：说明文件一个都不该出现
    const char *docs[] = {"metadata.json", "session.json", "ti_metadata.json",
                          "video_timestamps.csv", "depth_timestamps.csv",
                          "huawei_timestamps.csv", "ti_timestamps.csv",
                          "infrared_timestamps.csv"};
    bool noDocs = true;
    for (const char *name : docs) {
        noDocs = noDocs && !QFileInfo::exists(d.filePath(QString::fromLatin1(name)));
    }
    check(noDocs, "只有数据文件 + sync.csv（无 metadata/session/ti_metadata/时间戳表）");
    check(t0 > 0, "t0 取自录制窗口起点（不再落 session.json）");

    // 逐行解析；p.at() 的下标与 sync.csv 表头一一对应
    struct Row {
        qint64 pair = -1, ts = 0, off = 0, maxErr = -1;
        qint64 cts[4] = {0, 0, 0, 0};
        qint64 cerr[4] = {0, 0, 0, 0};
        bool has[4] = {false, false, false, false};
        QByteArray ref;
    };
    QList<Row> rows;
    bool headerOk = false, colsOk = true, mono = true, offOk = true, errOk = true;
    QFile csv(d.filePath(QStringLiteral("sync.csv")));
    if (csv.open(QIODevice::ReadOnly | QIODevice::Text)) {
        const QList<QByteArray> lines = csv.readAll().split('\n');
        csv.close();
        if (!lines.isEmpty()) {
            headerOk = lines.first().trimmed()
                       == "pairIdx,refModality,tsMs,offsetMs,videoTsMs,videoErrMs,"
                          "depthTsMs,depthErrMs,huaweiTsMs,huaweiErrMs,tiTsMs,"
                          "tiErrMs,infraredTsMs,infraredErrMs,maxAbsErrMs";
        }
        qint64 prevTs = 0;
        for (int li = 1; li < lines.size(); ++li) {
            const QByteArray line = lines.at(li).trimmed();
            if (line.isEmpty()) {
                continue;
            }
            const QList<QByteArray> p = line.split(',');
            if (p.size() < 13) {
                colsOk = false;
                continue;
            }
            Row r;
            r.pair = p.at(0).toLongLong();
            r.ref = p.at(1);
            r.ts = p.at(2).toLongLong();
            r.off = p.at(3).toLongLong();
            r.maxErr = p.last().toLongLong();  // maxAbsErrMs 恒为最后一列
            for (int c = 0; c < 4; ++c) {
                const int base = 4 + 2 * c;
                r.has[c] = !p.at(base).isEmpty();
                r.cts[c] = r.has[c] ? p.at(base).toLongLong() : 0;
                r.cerr[c] = r.has[c] ? p.at(base + 1).toLongLong() : 0;
            }
            if (prevTs > 0 && r.ts <= prevTs) {
                mono = false;
            }
            prevTs = r.ts;
            if (r.off != r.ts - t0) {
                offOk = false;
            }
            qint64 largest = 0;
            for (int c = 0; c < 4; ++c) {
                if (r.has[c] && r.cerr[c] != r.cts[c] - r.ts) {
                    errOk = false;
                }
                if (r.has[c]) {
                    largest = qMax(largest, qAbs(r.cerr[c]));
                }
            }
            if (largest != r.maxErr) {
                errOk = false;
            }
            rows.append(r);
        }
    }
    check(headerOk, "sync.csv 表头 = 15 列（对齐单元时刻 + 五路时刻/误差）");
    check(colsOk && !rows.isEmpty(), "sync.csv 每行 ≥13 列且有数据行");
    const int units = rows.size();
    if (units == 0) {
        std::printf("ALIGN-SELFTEST: FAIL —— sync.csv 没有任何对齐行\n");
        std::fflush(stdout);
        dataFeedTimer_.stop();
        stopVideoSource();
        QCoreApplication::exit(5);
        return;
    }
    check(mono, "tsMs 严格递增");
    check(offOk, "每行 offsetMs = tsMs - t0Ms");
    check(errOk, "每行 *ErrMs = *TsMs - tsMs，maxAbsErrMs 取到最大值");

    const bool tiJoined = !rows.isEmpty() && rows.first().has[3];
    bool pairOk = true, refOk = true, channelOk = true;
    for (int i = 0; i < units; ++i) {
        const Row &r = rows.at(i);
        pairOk = pairOk && r.pair == i;
        refOk = refOk && r.ref == rows.first().ref;
        channelOk = channelOk && r.has[0] && r.has[1] && r.has[2] && r.has[3] == tiJoined;
    }
    check(pairOk, "pairIdx 从 0 连续（就是四个数据文件里的帧号）");
    check(refOk, "refModality 全行一致（基准不漂移）");
    check(channelOk, tiJoined ? "四路列每行都有值" : "video/depth/huawei 有值、ti 列留空");

    check(rows.first().ref == QByteArrayLiteral("huawei"),
          "refModality = huawei（回放 12.5 fps 是最慢的一路）");

    // 四个数据文件：帧长定长，帧数必须都等于 units。宽高取自 video.avi 头
    // （RGB 与深度同一次 frameset 出帧，分辨率一致），不再读 metadata。
    const AviHeadInfo avi = readAviHead(d.filePath(QStringLiteral("video.avi")));
    const qint64 hSize = QFileInfo(d.filePath(QStringLiteral("huawei.dat"))).size();
    check(hSize > 0 && units > 0 && hSize % units == 0,
          "huawei.dat 字节数能被对齐单元数整除");
    bool hFrameOk = hSize > 0 && units > 0;
    if (hFrameOk) {
        QFile hf(d.filePath(QStringLiteral("huawei.dat")));
        const qint64 frameBytes = hSize / units;
        if (hf.open(QIODevice::ReadOnly)) {
            for (int i = 0; i < units && hFrameOk; ++i) {
                hf.seek(qint64(i) * frameBytes);
                hFrameOk = hf.read(4) == QByteArrayLiteral("ICLH");
            }
            hf.close();
        } else {
            hFrameOk = false;
        }
    }
    check(hFrameOk, "huawei.dat 第 i 帧确实从 i*frameBytes 开始（ICLH）");

    const int w = avi.width;
    const int h = avi.height;
    const qint64 dSize = QFileInfo(d.filePath(QStringLiteral("depth.raw"))).size();
    const qint64 frameBytes = qint64(w) * h * 2;
    check(w > 0 && h > 0 && frameBytes > 0 && dSize == frameBytes * units,
          "depth.raw 字节数 = 帧数 × AVI宽 × AVI高 × 2，且帧数 = 对齐单元数");
    bool depthNonZero = false;
    if (frameBytes > 0 && units > 0) {
        QFile df(d.filePath(QStringLiteral("depth.raw")));
        if (df.open(QIODevice::ReadOnly)) {
            const qint64 center = (qint64(h / 2) * w + w / 2) * 2;
            for (int i = 0; i < units && !depthNonZero; ++i) {
                df.seek(qint64(i) * frameBytes + center);
                QByteArray word = df.read(2);
                if (word.size() == 2
                    && (quint8(word.at(0)) != 0 || quint8(word.at(1)) != 0)) {
                    depthNonZero = true;
                }
            }
            df.close();
        }
    }
    check(depthNonZero, "depth.raw 抽样到非零深度");

    check(avi.frames == units && QFileInfo(d.filePath(QStringLiteral("video.avi"))).size() > 0,
          "AVI 头帧数 = 对齐单元数（帧率已被抽稀到基准帧率）");

    const qint64 tiSize = QFileInfo(d.filePath(QStringLiteral("ti.bin"))).size();
    if (tiJoined) {
        const qint64 tiFrame = iwr_ ? iwr_->params().frameBytes() : 0;
        check(tiSize > 0 && tiFrame > 0 && tiSize == tiFrame * units,
              "ti.bin 字节数 = 帧数 × frameBytes，且帧数 = 对齐单元数");
    } else {
        check(tiSize == 0 && !QFileInfo::exists(d.filePath(QStringLiteral("ti.bin"))),
              "TI 未参与，不建 ti.bin");
    }

    std::printf("ALIGN-SELFTEST: %d 个对齐单元，video=%d帧 depth=%lldB huawei=%lldB ti=%d帧\n",
                units, avi.frames, (long long)dSize, (long long)hSize, tiJoined ? units : 0);
    std::printf("ALIGN-SELFTEST: %s\n", ok ? "PASS" : "FAIL");
    std::fflush(stdout);
    dataFeedTimer_.stop();
    stopVideoSource();
    QCoreApplication::exit(ok ? 0 : 5);
}

// ---------------------------------------------------------------------------
// 真机端到端自测：RGB 与深度都从 RealSense 取，核对 AVI 帧号 ↔ 深度索引
// ---------------------------------------------------------------------------
void LiteMainWindow::startRealSenseSelfTest(int captureSeconds)
{
    rsSelfTest_ = true;
    // 自测是无人值守跑的：RealSense 的档位协商、MJPEG 是否被接受、降速原因
    // 全在 info 里，不转发到 stdout 就等于没有。界面日志照旧收一份。
    if (realSense_) {
        connect(realSense_, &RealSenseController::info, this,
                [](const QString &text) {
                    std::printf("RS-INFO: %s\n", text.toLocal8Bit().constData());
                    std::fflush(stdout);
                });
        connect(realSense_, &RealSenseController::errorOccurred, this,
                [](const QString &text) {
                    std::printf("RS-ERR: %s\n", text.toLocal8Bit().constData());
                    std::fflush(stdout);
                });
    }
    const int rsIndex = cameraCombo_->findData(QStringLiteral("realsense"));
    if (rsIndex < 0) {
        std::printf("RS-SELFTEST: 未检测到 RealSense SDK：%s\n",
                    RealSenseController::sdkStatusText().toLocal8Bit().constData());
        std::fflush(stdout);
        QCoreApplication::exit(2);
        return;
    }
    cameraCombo_->setCurrentIndex(rsIndex);
    if (!startRealSense()) {
        std::printf("RS-SELFTEST: RealSense 启动失败\n");
        std::fflush(stdout);
        QCoreApplication::exit(2);
        return;
    }
    std::printf("RS-SELFTEST: 设备已启动，1.5 秒后录制 %d 秒（RGB + Z16 深度）\n",
                captureSeconds);
    std::fflush(stdout);

    QTimer::singleShot(1500, this, [this, captureSeconds]() {
        connect(recorder_, &RecordingManager::recordingFinished, this,
                [this, captureSeconds](const QString &dirPath, int, qint64) {
            const QDir d(dirPath);
            // 帧数/宽高直接读 AVI 头（不再有 metadata.json）；RGB 与深度同帧，尺寸一致。
            const AviHeadInfo avi = readAviHead(d.filePath(QStringLiteral("video.avi")));
            const int aviFrames = avi.frames;
            const int w = avi.width;
            const int h = avi.height;
            const qint64 frameBytes = qint64(w) * h * 2;
            const QFileInfo aviInfo(d.filePath(QStringLiteral("video.avi")));
            const QFileInfo rawInfo(d.filePath(QStringLiteral("depth.raw")));
            // 时间记录只剩 sync.csv 一份：一行 = 一个对齐单元 = 四路各自的第 i 帧
            const QFileInfo syncInfo(d.filePath(QStringLiteral("sync.csv")));
            const qint64 t0Ms = recorder_->windowStartMs();

            int rows = 0;
            bool tsMono = true, offOk = true, errOk = true, colsOk = true;
            qint64 maxErrMs = 0, firstTs = 0;
            QFile csv(syncInfo.filePath());
            if (csv.open(QIODevice::ReadOnly | QIODevice::Text)) {
                const QByteArray all = csv.readAll();
                csv.close();
                const QList<QByteArray> lines = all.split('\n');
                qint64 prevTs = 0;
                for (int i = 1; i < lines.size(); ++i) {
                    const QByteArray line = lines.at(i).trimmed();
                    if (line.isEmpty()) {
                        continue;
                    }
                    const QList<QByteArray> p = line.split(',');
                    if (p.size() < 13) {
                        colsOk = false;
                        break;
                    }
                    // 列序：pairIdx,refModality,tsMs,offsetMs,
                    //       videoTsMs,videoErrMs,depthTsMs,depthErrMs,
                    //       huaweiTsMs,huaweiErrMs,tiTsMs,tiErrMs,
                    //       infraredTsMs,infraredErrMs,maxAbsErrMs
                    // 本次只启用视频+深度，读前 11 列即可（红外列忽略）
                    const qint64 ts = p.at(2).toLongLong();
                    const qint64 off = p.at(3).toLongLong();
                    if (prevTs > 0 && ts <= prevTs) {
                        tsMono = false;
                    }
                    prevTs = ts;
                    if (off != ts - t0Ms) {
                        offOk = false;
                    }
                    // 本次启用视频 + 深度：这两组列必须都有值，华为/TI 必须留空
                    if (p.at(4).isEmpty() || p.at(6).isEmpty()
                        || !p.at(8).isEmpty() || !p.at(10).isEmpty()) {
                        colsOk = false;
                    }
                    // 误差列必须等于「该路时刻 - 单元时刻」
                    const qint64 vErr = p.at(5).toLongLong();
                    const qint64 dErr = p.at(7).toLongLong();
                    if (vErr != p.at(4).toLongLong() - ts
                        || dErr != p.at(6).toLongLong() - ts) {
                        errOk = false;
                    }
                    maxErrMs = qMax(maxErrMs, p.at(12).toLongLong());
                    if (rows == 0) {
                        firstTs = ts;
                    }
                    ++rows;
                }
            }
            // 深度帧数 = sync 行数（四路帧数相等），帧长由 AVI 头尺寸推得
            const int depthFrames = rows;
            const qint64 expectBytes = frameBytes * depthFrames;
            // 抽中间一帧中心一行，确认真的写进了非零深度（不是空帧占位）
            int nonzero = 0;
            QFile raw(rawInfo.filePath());
            if (frameBytes > 0 && depthFrames > 0 && raw.open(QIODevice::ReadOnly)) {
                const qint64 mid = (depthFrames / 2) * frameBytes + (h / 2) * w * 2;
                if (raw.seek(mid)) {
                    const QByteArray sample = raw.read(qMin<qint64>(w * 2, 4096));
                    for (int i = 0; i + 1 < sample.size(); i += 2) {
                        const unsigned v = unsigned(quint8(sample.at(i)))
                                           | (unsigned(quint8(sample.at(i + 1))) << 8);
                        if (v != 0) {
                            ++nonzero;
                        }
                    }
                }
                raw.close();
            }

            const bool rgbOk = !lastCamImage_.isNull() && !lastDepthImage_.isNull();
            const bool tsOk = firstTs > 0
                              && qAbs(QDateTime::currentMSecsSinceEpoch() - firstTs)
                                     < qint64(captureSeconds) * 1000 + 10000;
            const bool ok = aviInfo.exists() && aviFrames > 0
                            && rawInfo.exists() && syncInfo.exists()
                            && depthFrames == aviFrames && rows == aviFrames
                            && expectBytes > 0 && rawInfo.size() == expectBytes
                            && colsOk && offOk && errOk && tsMono && maxErrMs <= 40
                            && nonzero > 0 && rgbOk && tsOk;

            std::printf("RS-SELFTEST: video.avi=%d 帧  depth=%d 帧 %dx%d  "
                        "raw=%lld B（应 %lld）  sync.csv=%d 行\n",
                        aviFrames, depthFrames, w, h,
                        (long long)rawInfo.size(), (long long)expectBytes, rows);
            std::printf("RS-SELFTEST: 列齐全=%d 偏移基准=%d 误差回算=%d 时刻递增=%d  "
                        "非零深度=%d  预览=%d  时间戳同源=%d  最大误差=%lld ms\n",
                        colsOk ? 1 : 0, offOk ? 1 : 0, errOk ? 1 : 0, tsMono ? 1 : 0,
                        nonzero, rgbOk ? 1 : 0, tsOk ? 1 : 0, (long long)maxErrMs);
            std::printf("RS-SELFTEST: %s\n", ok ? "PASS" : "FAIL");
            std::fflush(stdout);
            QCoreApplication::exit(ok ? 0 : 1);
        });

        RecordSaveOptions opt;
        opt.savePoints = false;
        opt.saveVideo = true;
        opt.saveRadar = false; // 没有雷达，只验证视频 + 深度链路
        opt.videoFromCameraFrames = true;
        opt.saveDepth = true;
        setCaptureMode(true);
        recorder_->setTiParams(tiParamsIfJoining());
        if (!recorder_->start(captureSeconds,
                              QStringList{QStringLiteral("rs-selftest")}, opt)) {
            std::printf("RS-SELFTEST: 采集启动失败\n");
            std::fflush(stdout);
            QCoreApplication::exit(3);
        }
    });
}

// ---------------------------------------------------------------------------
// 负载自测：RealSense 双流 + 雷达数据回放同时跑
//
// 现场症状是「RGB + 深度 + 雷达一起开，画面掉到几帧」。要分清是相机没给帧
// （USB 带宽）还是主机处理不过来，只能把两侧的计数摊开看：
//   · SDK 交付（采集线程）vs 处理（主线程）之差 = 主机侧积压
//   · 两个都比标称帧率低很多 = 相机侧没出帧
// 回放按真机速率喂（200 KB / 20 ms ≈ 10 MB/s），走的是与串口完全相同的
// 解析 + RD 路径，所以 CPU 侧的负载与现场一致；差别只在没有 USB 串口流量。
// ---------------------------------------------------------------------------
void LiteMainWindow::startLoadSelfTest(const QString &datPath, int seconds)
{
    QFile file(datPath);
    if (!file.open(QIODevice::ReadOnly)) {
        std::printf("LOAD: 无法打开 %s\n", datPath.toLocal8Bit().constData());
        std::fflush(stdout);
        QCoreApplication::exit(2);
        return;
    }
    loadedData_ = file.readAll();
    file.close();

    const int rsIndex = cameraCombo_->findData(QStringLiteral("realsense"));
    if (rsIndex < 0) {
        std::printf("LOAD: 未检测到 RealSense SDK：%s\n",
                    RealSenseController::sdkStatusText().toLocal8Bit().constData());
        std::fflush(stdout);
        QCoreApplication::exit(2);
        return;
    }
    cameraCombo_->setCurrentIndex(rsIndex);
    if (!startRealSense()) {
        std::printf("LOAD: RealSense 启动失败\n");
        std::fflush(stdout);
        QCoreApplication::exit(2);
        return;
    }
    std::printf("LOAD: 数据 %.1f MB，回放约 10 MB/s，观察 %d 秒\n",
                loadedData_.size() / (1024.0 * 1024.0), seconds);
    std::fflush(stdout);

    huaweiRdActive_ = true; // rs-load 自测也回放华为数据，照常画 RD
    QMetaObject::invokeMethod(parseWorker_, "resetParser", Qt::QueuedConnection);
    loadPos_ = 0;
    dataFeedTimer_.start(20);

    auto *tick = new QTimer(this);
    tick->setInterval(1000);
    connect(tick, &QTimer::timeout, this, [this, seconds, tick]() {
        static int t = 0;
        static qint64 prevEmitted = 0, prevProcessed = 0;
        static int prevStored = 0, prevRadar = 0;
        ++t;
        const qint64 emitted = realSense_ ? realSense_->framesEmitted() : 0;
        const qint64 processed = realSense_ ? realSense_->framesReceived() : 0;
        const int stored = cameraSync_ ? cameraSync_->framesStored() : 0;
        const int radar = processedFrames_;
        const qint64 latency = lastPaintedCamTsMs_ > 0
                                   ? QDateTime::currentMSecsSinceEpoch() - lastPaintedCamTsMs_
                                   : -1;
        std::printf("LOAD: t=%2ds  相机 交付 %3lld/s  处理 %4lld/s  入库 %5d/s"
                    "  （积压 %6lld，预览延迟 %7lld ms）  雷达 %8d 帧/s  深度滞后 %9d 帧\n",
                    t,
                    (long long)(emitted - prevEmitted),
                    (long long)(processed - prevProcessed),
                    stored - prevStored,
                    (long long)(emitted - processed),
                    (long long)latency,
                    radar - prevRadar,
                    realSense_ ? realSense_->staleDepthFrames() : 0);
        std::fflush(stdout);
        prevEmitted = emitted;
        prevProcessed = processed;
        prevStored = stored;
        prevRadar = radar;
        if (t >= seconds) {
            tick->stop();
            dataFeedTimer_.stop();
            stopVideoSource();
            QCoreApplication::exit(0);
        }
    });
    tick->start();
}

// ---------------------------------------------------------------------------
// 真机共存自测：串口（真实雷达推流）+ RealSense 双流同时工作
//
// 这是现场问题的完整复现：相机在 USB2 上和雷达串口抢带宽时，画面会掉到
// 2~3 fps、深度停滞几十秒。跑这个模式（默认 15fps 档）应当看到相机稳定在
// 标称帧率、雷达十几帧/秒、深度无滞后，才算修复成立。
//
// 结束时会把雷达切回命令模式（停止推流），不把设备留在推流状态。
// ---------------------------------------------------------------------------
void LiteMainWindow::startSerialLoadSelfTest(const QString &port, int seconds)
{
    refreshPorts();
    if (portCombo_->findText(port) < 0) {
        std::printf("SERIAL-LOAD: 没有名为 %s 的串口\n", port.toLocal8Bit().constData());
        std::fflush(stdout);
        QCoreApplication::exit(2);
        return;
    }
    portCombo_->setCurrentIndex(portCombo_->findText(port));
    QString err;
    if (!serialManager_->open(port, baudCombo_->currentText().toInt(), &err)) {
        std::printf("SERIAL-LOAD: 打开 %s 失败：%s\n",
                    port.toLocal8Bit().constData(), err.toLocal8Bit().constData());
        std::fflush(stdout);
        QCoreApplication::exit(2);
        return;
    }
    QMetaObject::invokeMethod(parseWorker_, "resetParser", Qt::QueuedConnection);

    // 配置文件候选路径与 startOfficialConfig 一致；这里先判存在，
    // 避免无人值守时弹出阻塞的 QMessageBox
    const QString root = AppPaths::rootDir();
    const QStringList candidates = {
        QDir(root).filePath(QStringLiteral("commond_official.txt")),
        QDir(root).filePath(QStringLiteral("commond/commond_official.txt")),
        QDir(QCoreApplication::applicationDirPath())
            .filePath(QStringLiteral("commond_official.txt"))};
    bool found = false;
    for (const QString &c : candidates) {
        found = found || QFile::exists(c);
    }
    if (!found) {
        std::printf("SERIAL-LOAD: 未找到 commond_official.txt\n");
        std::fflush(stdout);
        QCoreApplication::exit(2);
        return;
    }
    std::printf("SERIAL-LOAD: %s 已打开，下发官方配置（约 2 s）…\n",
                port.toLocal8Bit().constData());
    std::fflush(stdout);
    QTimer::singleShot(300, this, [this]() { startOfficialConfig(); });

    // 配置序列含 125 ms 校准等待与若干重试，实测 1~2 s 完成，这里留到 4 s。
    // 这台雷达偶发「配置后每帧只推 3064 个 chirp」的状态（解析器按 3072 判帧，
    // 于是整段数据全部作废，日志里是一串"帧被丢弃: 收到 3064 chirps"）。
    // 现场的做法就是再点一次一键配置，这里照做一次，避免把设备状态误当成
    // 相机的问题。
    QTimer::singleShot(4000, this, [this, seconds]() {
        if (processedFrames_ == 0) {
            std::printf("SERIAL-LOAD: 配置后没有完整雷达帧"
                        "（常见于每帧只推 3064 chirp），重发一次配置\n");
            std::fflush(stdout);
            startOfficialConfig();
            QTimer::singleShot(4000, this, [this, seconds]() {
                runSerialLoadSampling(seconds);
            });
            return;
        }
        runSerialLoadSampling(seconds);
    });
}

void LiteMainWindow::runSerialLoadSampling(int seconds)
{
    {
        if (!startRealSense()) {
            std::printf("SERIAL-LOAD: RealSense 启动失败\n");
            std::fflush(stdout);
            QCoreApplication::exit(2);
            return;
        }
        std::printf("SERIAL-LOAD: 相机已启动，采样 %d 秒\n", seconds);
        std::fflush(stdout);

        auto samples = std::make_shared<QVector<int>>();
        auto *tick = new QTimer(this);
        tick->setInterval(1000);
        connect(tick, &QTimer::timeout, this, [this, seconds, tick, samples]() {
            static int t = 0;
            static qint64 prevEmitted = 0, prevProcessed = 0;
            static int prevStored = 0, prevRadar = 0;
            static int totalRadarFrames = 0;
            ++t;
            const qint64 emitted = realSense_->framesEmitted();
            const qint64 processed = realSense_->framesReceived();
            const int stored = cameraSync_ ? cameraSync_->framesStored() : 0;
            const int radar = processedFrames_;
            const qint64 latency = lastPaintedCamTsMs_ > 0
                                       ? QDateTime::currentMSecsSinceEpoch() - lastPaintedCamTsMs_
                                       : -1;
            samples->append(stored - prevStored);
            totalRadarFrames += radar - prevRadar;
            std::printf("SERIAL-LOAD: t=%2ds  相机 交付 %3lld/s 处理 %4lld/s 入库 %5d/s"
                        "（积压 %6lld，预览延迟 %7lld ms）  雷达 %8d 帧/s  深度滞后 %9d 帧\n",
                        t,
                        (long long)(emitted - prevEmitted),
                        (long long)(processed - prevProcessed),
                        stored - prevStored,
                        (long long)(emitted - processed),
                        (long long)latency,
                        radar - prevRadar,
                        realSense_->staleDepthFrames());
            std::fflush(stdout);
            prevEmitted = emitted;
            prevProcessed = processed;
            prevStored = stored;
            prevRadar = radar;

            if (t < seconds) {
                return;
            }
            tick->stop();
            // 稳态判据：丢掉前 2 秒（SDK 首帧同步 + 配置收尾），取中位数
            QVector<int> v = *samples;
            if (v.size() > 2) {
                v.remove(0, 2);
            }
            std::sort(v.begin(), v.end());
            const int steady = v.isEmpty() ? 0 : v.at(v.size() / 2);
            // 标称帧率要在这个时候读：profileChanged 是采集线程异步发的，
            // startRealSense() 刚返回时 formatText() 还是请求值（30）
            const int nominal = realSense_->formatText().contains(QStringLiteral("@15")) ? 15 : 30;
            // 雷达一帧都没有时，这次运行并没有验证到"共存"，不能算通过
            const bool radarOk = totalRadarFrames > 0;
            const bool ok = steady >= int(nominal * 0.85)
                            && realSense_->staleDepthFrames() == 0 && radarOk;
            std::printf("SERIAL-LOAD: 相机稳态 %d fps（标称 %d），深度滞后 %d 帧，"
                        "雷达 %s\n",
                        steady, nominal, realSense_->staleDepthFrames(),
                        radarOk ? "正常出帧" : "没有出帧（共存未验证）");
            std::printf("SERIAL-LOAD: %s\n", ok ? "PASS" : "FAIL");
            std::fflush(stdout);

            stopVideoSource();
            // 别把雷达留在推流状态：切回命令模式后再退出
            stopRadar();
            QTimer::singleShot(1500, this, [ok]() { QCoreApplication::exit(ok ? 0 : 1); });
        });
        tick->start();
    }
}

// ---------------------------------------------------------------------------
// 摄像头
// ---------------------------------------------------------------------------
void LiteMainWindow::refreshCameras()
{
    const QString previous = cameraCombo_->currentText();
    cameraCombo_->clear();
    // itemData 存真实设备索引；文本只是给人看的描述，重名摄像头也稳。
    const QStringList names = CameraSyncController::cameraNames();
    for (int i = 0; i < names.size(); ++i) {
        cameraCombo_->addItem(names.at(i), i);
    }
    // SDK 是动态加载的，没装也要能把选项列出来并解释原因，而不是悄悄消失
    if (RealSenseController::sdkAvailable()) {
        cameraCombo_->addItem(QStringLiteral("RealSense（RGB + 深度）"),
                              QStringLiteral("realsense"));
    } else {
        cameraCombo_->addItem(QStringLiteral("RealSense（未检测到 SDK）"),
                              QStringLiteral("no-sdk"));
    }
    const int idx = cameraCombo_->findText(previous);
    if (idx >= 0) {
        cameraCombo_->setCurrentIndex(idx);
    }
    logMessage(QStringLiteral("[Camera] 刷新设备：UVC 摄像头 %1 个，RealSense %2")
                   .arg(names.size())
                   .arg(RealSenseController::sdkAvailable()
                            ? QStringLiteral("就绪")
                            : QStringLiteral("未检测到 SDK")));
}

bool LiteMainWindow::startRealSense()
{
    if (!cameraSync_ || !realSense_) {
        return false;
    }
    // 先把缓冲切成外部源模式，再启动 SDK 线程 —— 反过来的话，SDK 首帧会
    // 在 startExternal 之前到达而被丢掉。
    const QString fmt = QStringLiteral("RealSense RGB8 640x480@30 + Z16 深度");
    cameraSync_->stop();
    cameraSync_->startExternal(fmt);
    realSenseMode_ = true;
    saveDepthCheck_->setEnabled(true);
    lastDepthImage_ = QImage();
    lastDepthTsMs_ = 0;
    lastPaintedDepthTsMs_ = 0;
    depthQueue_.clear();
    if (!realSense_->start(640, 480, 30)) {
        cameraSync_->stop();
        realSenseMode_ = false;
        saveDepthCheck_->setEnabled(false);
        return false;
    }
    return true;
}

void LiteMainWindow::stopVideoSource()
{
    QElapsedTimer closeTimer;
    closeTimer.start();
    if (realSense_) {
        realSense_->stop();
    }
    if (cameraSync_) {
        cameraSync_->stop();
    }
    // 关闭摄像头是最容易卡 UI 的动作：相机/深度两条采集线程都要收尾。
    // 打开开关后打印实际耗时，现场可直接确认是否还在秒级卡顿。
    if (!qgetenv("RADAR_CLOSE_PROFILE").isEmpty()) {
        std::printf("[CLOSE] 摄像头+深度收尾 %lld ms\n",
                    static_cast<long long>(closeTimer.elapsed()));
        std::fflush(stdout);
    }
    realSenseMode_ = false;
    depthQueue_.clear();
    if (saveDepthCheck_) {
        saveDepthCheck_->setEnabled(false);
    }
    cameraButton_->setText(QStringLiteral("打开摄像头"));
    setStatusText(cameraStatusLabel_, QStringLiteral("Cam: 未开启"));
    lastCamImage_ = QImage();
    lastPaintedCamTsMs_ = 0;
    lastCamFrames_ = 0;
    hasCamOffset_ = false;
    lastDepthImage_ = QImage();
    lastDepthTsMs_ = 0;
    lastPaintedDepthTsMs_ = 0;
    videoLabel_->setPixmap(QPixmap());
    videoLabel_->setText(QStringLiteral("视频（等待摄像头）"));
    if (depthLabel_) {
        depthLabel_->setPixmap(QPixmap());
        depthLabel_->setText(QStringLiteral("深度图（选择 RealSense 视频源）"));
    }
}

void LiteMainWindow::onRealSenseFrame(const RealSenseFrame &frame)
{
    if (!realSenseMode_ || !cameraSync_) {
        return;
    }
    lastDepthImage_ = frame.depthPreview;
    lastDepthTsMs_ = frame.rgbTsMs;
    lastRsCenterM_ = frame.centerDistanceM;
    lastDepthOffsetMs_ = frame.depthTsMs - frame.rgbTsMs;

    // 彩色走与普通摄像头完全相同的缓冲 / 最近邻 / AVI 管线。
    // MJPEG 模式直接透传压缩流：省掉一次 921 KB 的跨线程位图拷贝，也省掉
    // 转换线程的 q90 重编码；只有设备不支持 MJPEG、回退到 RGB8 时才送 QImage。
    if (!frame.rgbJpeg.isEmpty()) {
        cameraSync_->submitExternalJpegFrame(frame.rgbTsMs, frame.rgbJpeg);
    } else if (!frame.rgb.isNull()
               && qEnvironmentVariableIsSet("RADAR_RS_FAKE_MJPEG")) {
        // 验证开关：本机 D435i 不提供 MJPEG 档，为了让"压缩流透传"这条链路
        // 能被真机跑到，这里把 RGB8 在应用侧编成 JPEG 再当 MJPEG 送下去。
        // 数据形态与真实 MJPEG 完全一致，下游（AVI 写入 / 深度配对）走的就是
        // 生产路径。只在自测时用，正常启动不会碰。
        QByteArray jpg;
        QBuffer buf(&jpg);
        buf.open(QIODevice::WriteOnly);
        if (frame.rgb.save(&buf, "JPG", 90)) {
            cameraSync_->submitExternalJpegFrame(frame.rgbTsMs, jpg);
        } else {
            cameraSync_->submitExternalFrame(frame.rgbTsMs, frame.rgb);
        }
    } else {
        cameraSync_->submitExternalFrame(frame.rgbTsMs, frame.rgb);
    }

    // 深度原始数据先按时间戳压进小队列，等这一帧的 JPEG 编码完成
    // （recordFrameReady）时再成对投递写线程，帧号才不会错开。
    if (frame.depthValid && recorder_ && recorder_->isRecording()
        && saveDepthCheck_ && saveDepthCheck_->isChecked()
        && saveVideoCheck_ && saveVideoCheck_->isChecked()) {
        DepthPayload d;
        d.rgbTsMs = frame.rgbTsMs;
        d.depthTsMs = frame.depthTsMs;
        d.width = frame.depthWidth;
        d.height = frame.depthHeight;
        d.depthScale = frame.depthScale;
        d.z16 = frame.depthZ16;
        depthQueue_.enqueue(d);
        while (depthQueue_.size() > 12) {
            depthQueue_.dequeue();
        }
    }
}

void LiteMainWindow::onCameraStartClicked()
{
    if (!cameraSync_ || !realSense_) {
        return;
    }
    if (cameraSync_->isRunning()) {
        stopVideoSource();
        logMessage(QStringLiteral("[Camera] 已关闭"));
        return;
    }
    const QString source = cameraCombo_->currentData().toString();
    if (source == QStringLiteral("no-sdk")) {
        QMessageBox::information(this, QStringLiteral("未检测到 RealSense SDK"),
                                 QStringLiteral("%1\n\n"
                                     "请安装 Intel RealSense SDK 2.0，或把 realsense2.dll "
                                     "放到程序目录 / 用 RADAR_REALSENSE_DLL 指定路径。")
                                     .arg(RealSenseController::sdkStatusText()));
        return;
    }

    bool ok = false;
    if (source == QStringLiteral("realsense")) {
        ok = startRealSense();
    } else {
        ok = cameraSync_->start(cameraCombo_->currentData().toInt());
        realSenseMode_ = false;
        saveDepthCheck_->setEnabled(false);
    }
    if (!ok) {
        setStatusText(cameraStatusLabel_, QStringLiteral("Cam: 打开失败"));
        return;
    }
    // 换了设备/重启了流：上一轮的时间戳与帧计数作废，否则第一屏的
    // "预览延迟"会算成一个天文数字
    lastCamImage_ = QImage();
    lastPaintedCamTsMs_ = 0;
    lastCamFrames_ = 0;
    hasCamOffset_ = false;
    lastDepthTsMs_ = 0;
    lastPaintedDepthTsMs_ = 0;
    cameraButton_->setText(QStringLiteral("关闭摄像头"));
    const QString fmt = cameraSync_->activeFormatText();
    setStatusText(cameraStatusLabel_, QStringLiteral("Cam: %1").arg(fmt));
    logMessage(QStringLiteral("[Camera] 采集格式 %1").arg(fmt));
}

void LiteMainWindow::onInfraredStartClicked()
{
    if (!infrared_) {
        return;
    }
    if (infrared_->isRunning()) {
        infrared_->stop();
        infraredButton_->setText(QStringLiteral("打开红外"));
        setStatusText(infraredStatusLabel_, QStringLiteral("IR: 已关闭"));
        lastInfraredImage_ = QImage();
        if (infraredLabel_) {
            infraredLabel_->setText(QStringLiteral("红外热像（已关闭）"));
        }
        logMessage(QStringLiteral("[红外] 已关闭"));
        return;
    }
    if (!IrCameraController::sdkAvailable()) {
        QMessageBox::information(this, QStringLiteral("红外 SDK 未就绪"),
                                 QStringLiteral("%1\n\n"
                                     "请确认 GuideUSB2LiveStream.dll 与 libusb0.dll 在程序目录，"
                                     "或用 RADAR_IR_DLL 指定 DLL 路径。")
                                     .arg(IrCameraController::sdkStatusText()));
        return;
    }
    if (!IrCameraController::devicePresent()) {
        QMessageBox::information(this, QStringLiteral("未检测到红外模组"),
                                 QStringLiteral("未找到 Mars 热像模组（USB VID_04B4&PID_F7F7）。\n"
                                     "请检查连接与 libusb-win32 驱动，再重试。"));
        return;
    }
    infraredFrames_ = 0;
    infrared_->start();
    infraredButton_->setText(QStringLiteral("关闭红外"));
    setStatusText(infraredStatusLabel_, QStringLiteral("IR: 256×192 启动中…"));
    logMessage(QStringLiteral("[红外] %1").arg(IrCameraController::sdkStatusText()));
}

// ---------------------------------------------------------------------------
// 采集
// ---------------------------------------------------------------------------
QString LiteMainWindow::sourceDescription() const
{
    if (serialManager_ && serialManager_->isOpen()) {
        return QStringLiteral("%1 @ %2").arg(portCombo_->currentText(), baudCombo_->currentText());
    }
    if (dataFeedTimer_.isActive()) {
        return QStringLiteral("回放文件");
    }
    return QStringLiteral("无数据源");
}

void LiteMainWindow::setCaptureMode(bool on)
{
    // 摄像头：只有采集期间才让它编码原始分辨率 JPEG（平时每帧编 1080p 是白烧 CPU）
    if (cameraSync_) {
        cameraSync_->setRecordMode(on && saveVideoCheck_->isChecked());
    }
    // 处理队列：采集期间一帧都不许丢（数据完整性优先）；平时只追最新一帧
    if (rdWorker_) {
        QMetaObject::invokeMethod(rdWorker_, "setKeepAllFrames", Qt::QueuedConnection,
                                  Q_ARG(bool, on));
    }
}

void LiteMainWindow::onRecordClicked()
{
    if (replay_ && replay_->isPlaying()) {
        QMessageBox::information(this, QStringLiteral("正在回放"),
                                 QStringLiteral("回放期间不能开始采集；请先点“停止回放”。\n"
                                                "回放只读采集目录，不会生成新的录制文件。"));
        return;
    }
    if (recorder_->isRecording()) {
        captureStopManual_ = true;
        captureStopClickMs_ = QDateTime::currentMSecsSinceEpoch();
        logMessage(QStringLiteral("[采集][时序] 点击停止 t=%1（距开录 %2 ms）")
                       .arg(captureStopClickMs_)
                       .arg(captureClickMs_ > 0 ? captureStopClickMs_ - captureClickMs_ : 0));
        // TI 雷达先收尾（它有自己的写线程），再收华为那套；两边都保留已采内容
        finishIwrSessionRecording(QStringLiteral("manual"));
        recorder_->stop(); // 提前停止也会完整落盘
        return;
    }

    // 点击时刻：整条采集延迟链的起点。后面每一步都跟它比，日志里能直接看出
    // "点了按钮之后到底等了多久才开始真正落盘"。
    captureClickMs_ = QDateTime::currentMSecsSinceEpoch();
    recorder_->setClickTimestamp(captureClickMs_);
    logMessage(QStringLiteral("[采集][时序] 点击按钮 t=%1").arg(captureClickMs_));

    const bool camRunning = cameraSync_ && cameraSync_->isRunning();
    const bool camWanted = saveVideoCheck_->isChecked();
    const bool radarWanted = saveRadarCheck_->isChecked();
    const bool serialReady = serialManager_ && serialManager_->isOpen();
    const bool iwrWanted = iwrSaveCheck_->isChecked();
    const bool iwrStreaming = iwr_ && iwr_->isRunning();
    const bool irWanted = saveInfraredCheck_->isChecked();
    const bool irRunning = infrared_ && infrared_->isRunning();

    if (irWanted && !irRunning) {
        logMessage(QStringLiteral("[采集] 注意：勾了保存红外，但红外未打开 —— 本次不会有 infrared.raw"));
    }
    if (camWanted && !camRunning) {
        logMessage(QStringLiteral("[采集] 注意：勾了保存视频，但摄像头没打开 —— 本次不会有 video.avi"));
    }
    if (radarWanted && !serialReady) {
        logMessage(QStringLiteral("[采集] 注意：勾了保存雷达数据，但串口没连 —— 本次不会有 huawei.dat"));
    }
    if (iwrWanted && !iwrStreaming) {
        logMessage(QStringLiteral("[采集] 注意：勾了保存 TI 雷达 ADC，但 IWR6843 没在推流 —— "
                                  "先在「IWR6843」分组点「开始推流」，本次不会有 ti.bin"));
    }

    RecordSaveOptions opt;
    opt.savePoints = false;               // 精简版不做点云
    opt.saveVideo = camWanted && camRunning;
    opt.saveRadar = radarWanted && serialReady;
    // 视频按相机自己的帧流写：相机 30fps 就存 30fps，播放时长与真实时间 1:1。
    // 若按雷达帧抽帧（~15.8fps），播放器多半按 30fps 播，5 秒录像会被播成
    // 2.6 秒的快放——这就是"视频里动作时刻对不上"的直接原因。
    opt.videoFromCameraFrames = opt.saveVideo;
    // 深度帧与 RGB 帧成对产生（同一次 frameset），所以深度必须与视频一起保存；
    // 界面上勾「保存深度」时会自动勾上「保存视频」，这里再兜一次底。
    opt.saveDepth = realSenseMode_ && realSense_ && realSense_->isRunning()
                    && saveDepthCheck_->isChecked() && opt.saveVideo;
    if (saveDepthCheck_->isChecked() && realSenseMode_ && !opt.saveDepth) {
        logMessage(QStringLiteral("[采集] 注意：本次不满足「RealSense 已运行 + 保存视频」，"
                                  "不写深度序列"));
    }
    opt.saveInfrared = irWanted && irRunning;

    // 深度必须配视频、TI 跟随采集，都不能单独成为一次采集；红外可独立落盘。
    if (!opt.saveVideo && !opt.saveRadar && !opt.saveInfrared) {
        QMessageBox::information(this, QStringLiteral("无可保存内容"),
                                 QStringLiteral("至少要保存一项：\n"
                                                "· 保存视频：需要先打开摄像头\n"
                                                "· 保存雷达数据：需要先连接串口\n"
                                                "· 保存红外：需要先打开红外热像"));
        return;
    }

    QStringList notes;
    notes.append(QStringLiteral("雷达: %1").arg(sourceDescription()));
    notes.append(camRunning ? QStringLiteral("相机: %1").arg(cameraSync_->activeFormatText())
                            : QStringLiteral("相机: 未开启（本次无视频帧）"));
    notes.append(QStringLiteral("模式: 精简版（只存四路原始数据，无 CFAR/点云）"));
    notes.append(QStringLiteral("各路一个数据文件，并且只存对齐之后的结果："
                                "video.avi / depth.raw / huawei.dat / ti.bin / infrared.raw "
                                "的帧数严格相等，第 i 帧就是第 i 个对齐单元"));
    notes.append(QStringLiteral("时间记录只有 sync.csv 一份：每行的 tsMs 是该对齐单元的时刻，"
                                "各路各自的 *ErrMs 是它们与这一时刻的偏差；"
                                "offsetMs = tsMs - t0（t0 = tsMs - offsetMs），不再另存说明文件"));

    // 开录前先把还压在等待队列里的帧放掉：它们的雷达时间戳早于本次采集起点，
    // 留在队列里会以"采集已开始"的身份被写进新目录
    flushAligned();
    logMessage(QStringLiteral("[采集][时序] 等待队列已清空 +%1 ms")
                   .arg(QDateTime::currentMSecsSinceEpoch() - captureClickMs_));

    // 同一次点击里，摄像头缓冲可能压着开录前几秒的画面，而这些帧没有全分辨率
    // JPEG（记录模式还没打开）。首帧配对按最近邻很可能取到它们，结果就是
    // 视频第一帧空缺、或者开头闪一段采集前的画面。直接砍掉点击之前的帧。
    if (cameraSync_ && cameraSync_->isRunning()) {
        cameraSync_->pruneBefore(captureClickMs_);
        logMessage(QStringLiteral("[采集][时序] 已丢弃点击前的相机帧，缓冲剩 %1 帧")
                       .arg(cameraSync_->bufferedCount()));
    }

    // 先切采集模式再开写：摄像头那边要"下一帧"才开始出原始 JPEG，
    // 反过来的话第一个雷达帧很可能拿不到视频（现场采集里见过首行为空）
    setCaptureMode(true);
    logMessage(QStringLiteral("[采集][时序] 已切采集模式 +%1 ms")
                   .arg(QDateTime::currentMSecsSinceEpoch() - captureClickMs_));

    // 本次会话的帧索引从零开始：上一次采集的帧号绝不能混进新的 sync.csv

    recorder_->setTiParams(tiParamsIfJoining());
    if (!recorder_->start(captureSecondsSpin_->value(), notes, opt)) {
        setCaptureMode(false);
        recordButton_->setText(QStringLiteral("开始采集"));
        setStatusText(recStatusLabel_, QStringLiteral("REC: 启动失败"));
        return;
    }
    // 到这里录制窗口已经打开，后续来一帧就落一帧。真正的首帧数据要等
    // 下一个雷达帧收齐（帧周期 ~63 ms）+ 对齐等待（~30 ms），见 firstFrameSaved 那条日志。
    logMessage(QStringLiteral("[采集][时序] 录制窗口打开 +%1 ms（此后到达的帧全部落盘）")
                   .arg(QDateTime::currentMSecsSinceEpoch() - captureClickMs_));

    // 四路同步：TI 雷达跟着同一次点击开始落盘，写进同一个会话目录（ti.bin），
    // 时间戳共用主机墙钟，t0 与华为那套的录制窗口起点完全一致。
    startIwrSessionRecording();
    logMessage(QStringLiteral("[采集][时序] 各路会话就绪 +%1 ms（TI %2 / 红外 %3）")
                   .arg(QDateTime::currentMSecsSinceEpoch() - captureClickMs_)
                   .arg(iwrRecorder_->isRecording() ? QStringLiteral("已接入")
                                                    : QStringLiteral("未接入"))
                   .arg(opt.saveInfrared ? QStringLiteral("已接入") : QStringLiteral("未接入")));

    // 播报与采集同时进行，不等它念完：精简版只录 MJPEG 视频、没有音轨，
    // 提示语不会混进录像；而"开始采集"要念一秒多，等它等于每次采集都白白
    // 多出一段"点下去没反应"的时间。
    if (announcer_) {
        announcer_->announceStart();
    }

    recordButton_->setText(QStringLiteral("停止采集"));
    setStatusText(recStatusLabel_, QStringLiteral("REC: running"));
    logMessage(QStringLiteral("[采集] 开始：时长 %1 s，保存 %2")
                   .arg(captureSecondsSpin_->value())
                   .arg(QStringList{opt.saveVideo ? QStringLiteral("视频") : QString(),
                                    opt.saveRadar ? QStringLiteral("雷达数据") : QString()}
                            .join(QStringLiteral(" + "))));
}

void LiteMainWindow::onCaptureCountdown(int remainingSec, int totalSec)
{
    if (remainingSec <= 0) {
        return;
    }
    recCountdownLabel_->setText(QString::number(remainingSec));
    recCountdownLabel_->setStyleSheet(
        remainingSec <= 5
            ? QStringLiteral("font-size:22px; font-weight:bold; color:#c0392b;")
            : QStringLiteral("font-size:22px; font-weight:bold; color:#2c3e50;"));
    setStatusText(recStatusLabel_, QStringLiteral("REC: 剩余 %1 / %2 s").arg(remainingSec).arg(totalSec));
}

// ---------------------------------------------------------------------------
// 数据链路
// ---------------------------------------------------------------------------

void LiteMainWindow::onFrameProcessed(const QImage &rdImage, qint64 frameTimestampMs,
                                      int chirpCount, int sampleCount)
{
    ++framesThisSecond_;
    ++processedFrames_;

    // 不在这里立刻配对：此刻摄像头缓冲里只有「雷达帧之前」的画面，
    // 最近邻会一律往前取（实测中位数 -23 ms），比完整版差了半帧。
    // 压进队列，等该帧时间点之后的摄像头画面上库再配对。
    PendingAlign item;
    item.rdImage = rdImage;
    item.tsMs = frameTimestampMs;
    item.chirpCount = chirpCount;
    item.sampleCount = sampleCount;
    pendingAlign_.enqueue(item);
    flushAligned();
}

// 尝试放出等待队列里的帧。FIFO 顺序不变，所以落盘顺序与雷达帧顺序一致。
//
// 何时算"可以配对"：
//   1) 摄像头缓冲里已经有时间戳 ≥ 雷达帧时间戳的画面（两侧都有候选，
//      最近邻才真的最近）；或
//   2) 已经等够 kAlignWaitMaxMs（摄像头掉线/卡住时不能把链路堵死）；或
//   3) 摄像头没开（没有什么可对齐的，立即处理）。
void LiteMainWindow::flushAligned()
{
    while (!pendingAlign_.isEmpty()) {
        const qint64 tsMs = pendingAlign_.head().tsMs;
        const bool camRunning = cameraSync_ && cameraSync_->isRunning();
        const bool ready = !camRunning
                           || cameraSync_->newestTs() >= tsMs
                           || (QDateTime::currentMSecsSinceEpoch() - tsMs) >= kAlignWaitMaxMs;
        if (!ready) {
            break;
        }
        const PendingAlign item = pendingAlign_.dequeue();
        deliverAlignedFrame(item.tsMs, item.rdImage, item.chirpCount, item.sampleCount);
    }

    if (pendingAlign_.isEmpty()) {
        alignTimer_.stop();
    } else if (!alignTimer_.isActive()) {
        alignTimer_.start();
    }
}

void LiteMainWindow::deliverAlignedFrame(qint64 tsMs, const QImage &rdImage,
                                        int chirpCount, int sampleCount)
{
    // 摄像头对齐：用雷达帧的采集时刻去缓冲里取最近邻（管线延迟被天然抵消）
    QImage camImage;
    QByteArray camJpeg;
    QSize camJpegSize;
    bool hasCam = false;
    qint64 camOffsetMs = 0;
    if (cameraSync_ && cameraSync_->isRunning()) {
        camImage = cameraSync_->frameNearest(tsMs, &camOffsetMs, &camJpeg, &camJpegSize);
        hasCam = !camImage.isNull();
    }

    // 界面按最小间隔重绘：RD 谱放大是这个窗口里唯一占主线程的活，
    // 而它只影响观感，不影响采集内容
    const qint64 now = QDateTime::currentMSecsSinceEpoch();
    if (now - lastUiPaintMs_ >= kUiPaintIntervalMs) {
        lastUiPaintMs_ = now;
        if (!rdImage.isNull()) {
            lastRdImage_ = rdImage;
            paintRd();
        }
    }
    // 视频预览这里不画 —— 它由 cameraLiveTimer_ 以 30 Hz 独立驱动。
    // 只记住本次对齐偏移，状态栏每秒刷新时显示（那是"落盘视频与雷达帧的偏差"，
    // 与预览延迟是两回事）。
    if (hasCam) {
        lastCamOffsetMs_ = camOffsetMs;
        hasCamOffset_ = true;
    }
    lastRadarFrameTsMs_ = tsMs;

    // 采集：把该帧（时间戳 + 对齐的视频 JPEG）交给写线程
    if (recorder_ && recorder_->isRecording()) {
        recorder_->onRadarFrame(chirpCount, sampleCount, tsMs,
                                camJpeg, camJpegSize.width(), camJpegSize.height(),
                                hasCam, camOffsetMs);
    }
}

// 断开串口/切换数据源时把华为 RD 清回占位状态。
// 有三处会把它画回来，必须一起处理，否则清完又冒出来：
//   1) rdWorker_ 队列里还没算完的帧 → clear() 清队列；
//   2) lastRdImage_ 缓存（resizeEvent 会拿它重画）→ 置空；
//   3) onFrameProcessed 的定时绘制 → huaweiRdActive_ 关掉。
void LiteMainWindow::clearHuaweiRd()
{
    huaweiRdActive_ = false;
    lastRdImage_ = QImage();
    if (rdWorker_) {
        QMetaObject::invokeMethod(rdWorker_, "clear", Qt::QueuedConnection);
    }
    if (rdMapLabel_) {
        rdMapLabel_->setPixmap(QPixmap());
        rdMapLabel_->setText(QStringLiteral("华为雷达 RD 谱（等待雷达帧）"));
    }
}

void LiteMainWindow::paintRd()
{
    if (!huaweiRdActive_ || lastRdImage_.isNull() || !rdMapLabel_) {
        return;
    }
    // RD 谱本身只有 128x128，放大用平滑插值观感更好（80 ms 一次，代价可忽略）
    rdMapLabel_->setPixmap(QPixmap::fromImage(lastRdImage_)
                               .scaled(rdMapLabel_->size(), Qt::KeepAspectRatio,
                                       Qt::SmoothTransformation));
}

void LiteMainWindow::paintVideo()
{
    if (lastCamImage_.isNull() || !videoLabel_) {
        return;
    }
    // 预览图已经是 640 宽，再放大到面板用快速变换（平滑缩放 1080p 是本函数最贵的一步）
    videoLabel_->setPixmap(QPixmap::fromImage(lastCamImage_)
                               .scaled(videoLabel_->size(), Qt::KeepAspectRatio,
                                       Qt::FastTransformation));
}

void LiteMainWindow::paintDepth()
{
    if (lastDepthImage_.isNull() || !depthLabel_) {
        return;
    }
    depthLabel_->setPixmap(QPixmap::fromImage(lastDepthImage_)
                               .scaled(depthLabel_->size(), Qt::KeepAspectRatio,
                                       Qt::FastTransformation));
}

void LiteMainWindow::paintIwrRd()
{
    if (lastIwrRdImage_.isNull() || !iwrRdLabel_) {
        return;
    }
    // N（距离）× loops（多普勒）放大到面板宽度，和华为 RD 谱一样用平滑插值
    iwrRdLabel_->setPixmap(QPixmap::fromImage(lastIwrRdImage_)
                               .scaled(iwrRdLabel_->size(), Qt::KeepAspectRatio,
                                       Qt::SmoothTransformation));
}

void LiteMainWindow::resizeEvent(QResizeEvent *event)
{
    QMainWindow::resizeEvent(event);
    // 状态栏宽度变了，按新宽度重新省略；完整文本仍在 tooltip / 缓存里
    refreshStatusTexts();
    // 缩放后旧 pixmap 会被拉伸得模糊，用缓存的最后一帧按新尺寸重画
    paintRd();
    paintVideo();
    paintDepth();
    paintIwrRd();
}

void LiteMainWindow::updateStatus()
{
    const double rxMbps = double(rxBytesThisSecond_) / 1024.0 / 1024.0;
    rxRateLabel_->setText(QStringLiteral("RX: %1 MB/s").arg(rxMbps, 0, 'f', 3));
    frameRateLabel_->setText(QStringLiteral("帧率: %1 帧/秒").arg(framesThisSecond_));
    parserLabel_->setText(QStringLiteral("解析: %1 fps").arg(parserFps_, 0, 'f', 2));
    rxBytesThisSecond_ = 0;
    framesThisSecond_ = 0;

    if (cameraSync_ && cameraSync_->isRunning()) {
        updateCameraStatus();
    }
}

// 摄像头状态一行字：采集格式 + 缓冲帧数 + 预览延迟 + 落盘对齐偏差。
// 预览延迟 = 现在 - 最近一次上屏那帧的采集时刻，是「画面从被相机采到、到
// 出现在屏幕上」的端到端延迟（含相机驱动内部缓冲 + 转换 + 重绘），也是判断
// "是不是还慢半拍"最直接的数字。真机上稳定在 1~3 帧就是正常的。
void LiteMainWindow::updateCameraStatus()
{
    if (!cameraStatusLabel_ || !cameraSync_ || !cameraSync_->isRunning()) {
        return;
    }
    // 相机实际帧率 = 这一秒新增的入库帧数。驱动降帧（低光自动降速、
    // USB 带宽不够、格式协商到了低帧率档）时它会直接掉下来，比"看着卡"可靠。
    const int stored = cameraSync_->framesStored();
    const int camFps = (stored >= lastCamFrames_) ? (stored - lastCamFrames_) : 0;
    lastCamFrames_ = stored;

    QString text = QStringLiteral("Cam: %1 | %2 fps | 缓冲 %3 帧")
                       .arg(cameraSync_->activeFormatText())
                       .arg(camFps)
                       .arg(cameraSync_->bufferedCount());
    // 对齐偏差的理论上限 = 半个实测帧周期（30fps → 17 ms）。落盘对齐一旦超过
    // 它，就说明那一帧没有对应画面（该行视频列为空），而不是"配得不准"。
    const qint64 interval = cameraSync_->frameIntervalMs();
    if (interval > 0) {
        text += QStringLiteral(" | 对齐≤%1 ms").arg(interval / 2);
    }
    if (lastPaintedCamTsMs_ > 0) {
        const qint64 latency = QDateTime::currentMSecsSinceEpoch() - lastPaintedCamTsMs_;
        text += QStringLiteral(" | 预览延迟 %1 ms").arg(latency);
    }
    if (hasCamOffset_) {
        text += QStringLiteral(" | 落盘对齐 %1%2 ms")
                    .arg(lastCamOffsetMs_ >= 0 ? QStringLiteral("+") : QString())
                    .arg(lastCamOffsetMs_);
    }
    if (realSenseMode_ && realSense_) {
        // 两路 sensor 曝光独立：这个差值用来判断「同一次 frameset 里的深度
        // 是不是真的与 RGB 同刻」，正常在零附近抖动；持续几十毫秒说明驱动
        // 在复用上一帧深度，深度数据要按各自时间戳使用。
        text += QStringLiteral(" | 深度中心 %1 m | RGB/深度时差 %2 ms | SDK 交付 %3 / 处理 %4")
                    .arg(lastRsCenterM_, 0, 'f', 2)
                    .arg(lastDepthOffsetMs_)
                    .arg(realSense_->framesEmitted())
                    .arg(realSense_->framesReceived());
        // 交付 >> 处理 = 主线程积压（我们的问题）；两者都很小 = 相机没出帧
        // （USB 带宽的问题）。这一句就是现场判断该往哪边查的依据。
        const qint64 backlog = realSense_->framesEmitted() - realSense_->framesReceived();
        if (backlog > 5) {
            text += QStringLiteral("（积压 %1）").arg(backlog);
        }
        if (realSense_->staleDepthFrames() > 0) {
            text += QStringLiteral(" | 深度滞后 %1 帧").arg(realSense_->staleDepthFrames());
        }
    }
    setStatusText(cameraStatusLabel_, text);

    // 每 10 秒往日志里落一条，现场只拿到 logs/ 也能判断链路是否健康：
    // fps 掉没掉、预览延迟是不是在慢慢上涨（上涨=有队列在堆积）。
    if (++camStatusLogTick_ >= 10) {
        camStatusLogTick_ = 0;
        // 时钟来源决定对齐精度：设备时间戳（WMF 帧时刻）抖动只有毫秒级，
        // 退回到达时刻则受 USB/驱动排队影响，能到几十毫秒
        LogManager::instance().write(QStringLiteral("CAM"),
                                     text + QStringLiteral(" | 时钟 %1")
                                                .arg(cameraSync_->clockText()),
                                     false);
    }
}

void LiteMainWindow::logMessage(const QString &message)
{
    // 落文件 + 显示界面，由 LogManager 一次完成
    LogManager::instance().write(QStringLiteral("APP"), message);
    // 无界面自测时把日志也打到标准输出：CLI 每行命令的回应、DCA 的 ACK 都在
    // 这里，不镜像的话只能事后去翻 logs\，排查要多绕一圈
    if (headless_) {
        std::printf("    %s\n", message.toStdString().c_str());
        std::fflush(stdout);
    }
}

// ---------------------------------------------------------------------------
// IWR6843（TI IWR6843 + DCA1000EVM）—— 与华为雷达并行的第二条采集通道
// ---------------------------------------------------------------------------
QString LiteMainWindow::resolveIwrConfigPath() const
{
    // 与 commond_official.txt 同一套查找顺序：程序根目录优先，其次源码里的 config/
    const QString root = AppPaths::rootDir();
    const QString exeDir = QCoreApplication::applicationDirPath();
    const QStringList candidates = {
        QDir(root).filePath(QStringLiteral("config/iwr6843_config.txt")),
        QDir(root).filePath(QStringLiteral("iwr6843_config.txt")),
        QDir(exeDir).filePath(QStringLiteral("iwr6843_config.txt")),
        QDir(exeDir).filePath(QStringLiteral("../config/iwr6843_config.txt")),
    };
    for (const QString &c : candidates) {
        if (QFile::exists(c)) {
            return c;
        }
    }
    return candidates.first();
}

void LiteMainWindow::refreshIwrPorts()
{
    const QString prev = iwrPortCombo_->currentText();
    iwrPortCombo_->clear();
    const QStringList ports = Iwr6843Radar::listCliPorts();
    if (ports.isEmpty()) {
        iwrPortCombo_->addItem(QStringLiteral("未检测到 XDS110"));
        iwrStartButton_->setEnabled(false);
    } else {
        iwrPortCombo_->addItems(ports);
        iwrStartButton_->setEnabled(true);
        const int idx = iwrPortCombo_->findText(prev);
        if (idx >= 0) {
            iwrPortCombo_->setCurrentIndex(idx);
        }
    }
    if (!iwr_->isRunning()) {
        const bool cfgOk = QFile::exists(iwrConfigPath_);
        setStatusText(iwrStatusLabel_, QStringLiteral("IWR6843: %1 · 配置 %2")
                                     .arg(ports.isEmpty() ? QStringLiteral("未检测到 CLI 口")
                                                          : ports.join(QLatin1Char('/')))
                                     .arg(cfgOk ? QFileInfo(iwrConfigPath_).fileName()
                                                : QStringLiteral("缺失（%1）").arg(iwrConfigPath_)));
        if (!cfgOk) {
            iwrStartButton_->setEnabled(false);
        }
    }
}

void LiteMainWindow::onIwrStartClicked()
{
    if (iwr_->isRunning()) {
        return;
    }
    const QString port = iwrPortCombo_->currentText();
    if (port.isEmpty() || port.startsWith(QStringLiteral("未检测到"))) {
        logMessage(QStringLiteral("[IWR6843] 没有可用的 CLI 串口（XDS110 Application/User UART）"));
        return;
    }
    Iwr6843Params params;
    QString err;
    if (!parseIwr6843Config(iwrConfigPath_, &params, &err)) {
        logMessage(QStringLiteral("[IWR6843] 配置解析失败：%1").arg(err));
        setStatusText(iwrStatusLabel_, QStringLiteral("IWR6843: 配置解析失败 — %1").arg(err));
        return;
    }
    // RD worker 的参数必须在它自己的线程里设置（FFT 计划在 setParams 里重建）
    QMetaObject::invokeMethod(
        iwrRdWorker_, [w = iwrRdWorker_, params]() { w->setParams(params); },
        Qt::QueuedConnection);

    if (!iwr_->start(port, iwrConfigPath_, QStringLiteral("192.168.33.30"), &err)) {
        logMessage(QStringLiteral("[IWR6843] 启动失败：%1").arg(err));
        setStatusText(iwrStatusLabel_, QStringLiteral("IWR6843: 启动失败 — %1").arg(err));
        return;
    }
    iwrRdFrames_ = 0;
    iwrPeakX_ = -1;
    iwrPeakY_ = -1;
    iwrPeakDb_ = 0.0;
    iwrPeakDetected_ = false;

    // 推流本身不落盘：四路同步采集由「开始采集」统一起停（见 onRecordClicked），
    // 只有无人值守自测自己管自己的落盘窗口
    if (iwrSelfTest_) {
        QString recErr;
        if (!iwrRecorder_->start(params, true, &recErr)) {
            logMessage(QStringLiteral("[IWR6843] 自测落盘启动失败：%1").arg(recErr));
        }
    }
    logMessage(QStringLiteral("[IWR6843] 推流已启动（约 7.9 MB/s）；"
                              "点「开始采集」后才会把 ADC 写进会话目录"));
}

void LiteMainWindow::onIwrStopClicked()
{
    QElapsedTimer closeTimer;
    closeTimer.start();
    iwr_->stop();
    if (iwrRecorder_->isRecording()) {
        // 采集还没停就先把推流掐了：这次会话的 TI 数据只覆盖到这一步，明确告警，
        // 免得事后以为四路是齐的
        logMessage(QStringLiteral("[IWR6843] 警告：采集尚未结束就停了推流，"
                                  "本次会话的 ti.bin 提前截断"));
        QJsonObject meta = iwr_->params().toJson();
        meta["stopReason"] = QStringLiteral("manual");
        iwrRecorder_->finish(meta);
    }
    if (!qgetenv("RADAR_CLOSE_PROFILE").isEmpty()) {
        std::printf("[CLOSE] TI 推流收尾 %lld ms\n",
                    static_cast<long long>(closeTimer.elapsed()));
        std::fflush(stdout);
    }
}

void LiteMainWindow::onIwrRdImage(const QImage &image, qint64 tsMs)
{
    Q_UNUSED(tsMs)
    lastIwrRdImage_ = image;
    ++iwrRdFrames_;
    paintIwrRd();
}

void LiteMainWindow::onIwrRdPeak(int x, int y, double db, bool detected, qint64 tsMs)
{
    Q_UNUSED(tsMs)
    iwrPeakX_ = x;
    iwrPeakY_ = y;
    iwrPeakDb_ = db;
    iwrPeakDetected_ = detected;
    // 每帧都刷：这一行显示的就是传感器当前这帧读到的峰值，不攒一秒、不做平均
    refreshIwrStatusLabel();
}

void LiteMainWindow::onIwrStatsText(const QString &text)
{
    iwrStatsText_ = text;
    refreshIwrStatusLabel();
}

void LiteMainWindow::refreshIwrStatusLabel()
{
    if (!iwrStatusLabel_) {
        return;
    }
    QString line = iwrStatsText_.isEmpty() ? QStringLiteral("IWR6843: —") : iwrStatsText_;
    const qint64 skipped = iwrRdWorker_ ? iwrRdWorker_->skippedGapFrames() : 0;
    if (skipped > 0) {
        // 跳过的是「补过零」的坏帧：告诉用户画面为什么偶尔停一下
        line += QStringLiteral(" · 跳过 %1").arg(skipped);
    }
    if (iwrPeakX_ >= 0) {
        if (iwrPeakDetected_) {
            // 速度维补零到 2×loops：一列 = 一个更细的多普勒 bin，零速在第 loops 行
            const Iwr6843Params &ip = iwr_->params();
            const int zeroRow = ip.rdVelocityBins() / 2;
            const double v = (iwrPeakY_ - zeroRow) * ip.rdVelocityResolutionMps();
            line += QStringLiteral(" · 峰值 R%1/D%2 %3 dB · v=%4%5 m/s")
                        .arg(iwrPeakX_)
                        .arg(iwrPeakY_)
                        .arg(iwrPeakDb_, 0, 'f', 1)
                        .arg(v >= 0.0 ? QStringLiteral("+") : QString())
                        .arg(v, 0, 'f', 2);
        } else {
            // 没过阈值：全图最强点只比噪声中值高不到 16 dB，按噪声峰处理
            line += QStringLiteral(" · 无目标（最强 %1 dB，与噪声中值相近）")
                        .arg(iwrPeakDb_, 0, 'f', 1);
        }
    }
    if (iwrStatusLabel_->text() != line) {
        setStatusText(iwrStatusLabel_, line);
    }
}

bool LiteMainWindow::tiWillJoinSession() const
{
    // 与 startIwrSessionRecording 的准入条件保持一致：TI 在推流、勾了保存、
    // 记录器还没在录。少了任何一条，这一路本次就不参与对齐（sync.csv 里留空）。
    return iwr_ && iwr_->isRunning() && iwrRecorder_ && !iwrRecorder_->isRecording()
           && iwrSaveCheck_ && iwrSaveCheck_->isChecked()
           && iwr_->params().frameBytes() > 0;
}

QJsonObject LiteMainWindow::tiParamsIfJoining() const
{
    return tiWillJoinSession() ? iwr_->params().toJson() : QJsonObject();
}

void LiteMainWindow::startIwrSessionRecording()
{
    if (!iwrRecorder_ || iwrRecorder_->isRecording() || !iwr_ || !iwr_->isRunning()) {
        return;
    }
    if (!iwrSaveCheck_->isChecked()) {
        return;
    }
    // 四路同目录：会话根目录下直接放 ti.bin，不分子目录。
    // 会话模式本类不建任何文件 —— 整帧交给会话写线程，和视频/深度/华为一起
    // 对齐，只有四路都配上的帧才写进 ti.bin，所以四个数据文件帧数严格相等。
    const QString dir = recorder_->dirPath();
    // sink 跑在 UDP 收包线程里，只做一次投递（onTiFrame 内部就是投递）
    iwrRecorder_->setSessionSink([this](const QByteArray &frame, qint64 tsMs,
                                       int packets, bool gapFilled) {
        if (recorder_) {
            recorder_->onTiFrame(frame, tsMs, packets, gapFilled);
        }
    });
    QString err;
    if (!iwrRecorder_->startSession(dir, recorder_->windowStartMs(), &err)) {
        logMessage(QStringLiteral("[IWR6843] 本会话落盘启动失败：%1（本次没有 TI 数据）").arg(err));
        return;
    }
    logMessage(QStringLiteral("[IWR6843] 已接入本次采集：%1（与另外三路对齐后写 ti.bin）")
                   .arg(QDir::toNativeSeparators(dir)));
}

void LiteMainWindow::finishIwrSessionRecording(const QString &reason)
{
    if (!iwrRecorder_ || !iwrRecorder_->isRecording()) {
        return;
    }
    QJsonObject meta = iwr_->params().toJson();
    meta["stopReason"] = reason;
    iwrRecorder_->finish(meta);
    // 会话模式下没有自己的写线程要等：这些帧已经进了对齐队列，会由
    // record-writer 的收尾一并 flush（见 RecordingWriter::finish）
    logMessage(QStringLiteral("[IWR6843] 本会话停止收帧（%1），剩余帧交给对齐队列").arg(reason));
}


// 采集目录只留数据文件 + sync.csv：session.json / metadata.json / ti_metadata.json
// 这类说明文件已全部取消。t0 不再单独落盘，但每一行的 offsetMs = tsMs - t0 已把
// 基准记在 sync.csv 里（t0 = tsMs - offsetMs），信息没有丢失。

void LiteMainWindow::onIwrAligned(int dropSamples, double sharpness)
{
    if (dropSamples < 0) {
        logMessage(QStringLiteral("[IWR6843] 流起点对齐失败（锐度不足），"
                                  "按 0 起点接收 —— RD 图可能出现梳状条纹，建议重跑"));
        return;
    }
    logMessage(QStringLiteral("[IWR6843] 流起点对齐：丢弃 %1 个样本（锐度 %2）")
                   .arg(dropSamples)
                   .arg(sharpness, 0, 'f', 1));
}

// ---------------------------------------------------------------------------
// IWR6843 真机自测（--iwr-selftest <秒>）
// ---------------------------------------------------------------------------
void LiteMainWindow::startIwr6843SelfTest(int seconds)
{
    iwrSelfTest_ = true;
    headless_ = true;
    iwrSelfTestSeconds_ = seconds > 0 ? seconds : 8;
    iwrSelfTestPhase_ = 0;
    iwrSelfTestStartMs_ = QDateTime::currentMSecsSinceEpoch();
    iwrSelfTestEndMs_ = 0;
    iwrSelfTestTimer_.start();
    std::printf("IWR-SELFTEST: CLI/配置定位，准备启动（录制 %d 秒）\n", iwrSelfTestSeconds_);
    std::fflush(stdout);
    onIwrStartClicked();
}

void LiteMainWindow::startIwrListenSelfTest(int seconds)
{
    iwrSelfTest_ = true;
    headless_ = true;
    iwrSelfTestSeconds_ = seconds > 0 ? seconds : 6;
    iwrSelfTestPhase_ = 0;
    iwrSelfTestStartMs_ = QDateTime::currentMSecsSinceEpoch();
    iwrSelfTestEndMs_ = 0;
    iwrSelfTestTimer_.start();
    iwrRdFrames_ = 0;
    iwrPeakX_ = -1;
    iwrPeakY_ = -1;
    iwrPeakDb_ = 0.0;
    iwrPeakDetected_ = false;

    Iwr6843Params params;
    QString err;
    if (!parseIwr6843Config(iwrConfigPath_, &params, &err)) {
        std::printf("IWR-LISTEN: 配置解析失败 —— %s\n", err.toLocal8Bit().constData());
        std::fflush(stdout);
        QCoreApplication::exit(2);
        return;
    }
    QMetaObject::invokeMethod(
        iwrRdWorker_, [w = iwrRdWorker_, params]() { w->setParams(params); },
        Qt::QueuedConnection);
    if (!iwr_->startListenOnly(iwrConfigPath_, QStringLiteral("192.168.33.30"), &err)) {
        std::printf("IWR-LISTEN: 启动失败 —— %s\n", err.toLocal8Bit().constData());
        std::fflush(stdout);
        QCoreApplication::exit(2);
        return;
    }
    QString recErr;
    if (!iwrRecorder_->start(params, true, &recErr)) {
        std::printf("IWR-LISTEN: 落盘启动失败 —— %s\n", recErr.toLocal8Bit().constData());
        std::fflush(stdout);
    }
    std::printf("IWR-LISTEN: 只听模式，录 %d 秒（等 tools/fake_dca.py 的合成数据）\n",
                iwrSelfTestSeconds_);
    std::fflush(stdout);
}

// ---------------------------------------------------------------------------
// 四路会话自测（--session-selftest <秒>）
//
// 没有相机、没有华为雷达、也没有真 TI 雷达时，唯一能端到端验证「四路同步采集」
// 的办法：用 tools/fake_dca.py 往 4098 灌合成 ADC，走一遍
// 「出帧 → 开始采集 → TI 落进会话目录 → 到时自动收尾 → 核对 csv 的 t0 基准」。
// ---------------------------------------------------------------------------
void LiteMainWindow::startSessionSelfTest(int seconds, int stallMs)
{
    sessionSelfTest_ = true;
    sessionSelfTestStarted_ = false;
    sessionSelfTestSeconds_ = seconds > 0 ? seconds : 6;
    sessionSelfTestStallMs_ = qMax(0, stallMs);
    sessionSelfTestStallDone_ = false;
    sessionSelfTestStartMs_ = QDateTime::currentMSecsSinceEpoch();
    sessionSelfTestTimer_.setInterval(200);
    sessionSelfTestTimer_.start();

    headless_ = true;
    Iwr6843Params params;
    QString err;
    if (!parseIwr6843Config(iwrConfigPath_, &params, &err)) {
        std::printf("SESSION-SELFTEST: 配置解析失败 —— %s\n", err.toLocal8Bit().constData());
        std::fflush(stdout);
        QCoreApplication::exit(2);
        return;
    }
    QMetaObject::invokeMethod(
        iwrRdWorker_, [w = iwrRdWorker_, params]() { w->setParams(params); },
        Qt::QueuedConnection);
    if (!iwr_->startListenOnly(iwrConfigPath_, QStringLiteral("192.168.33.30"), &err)) {
        std::printf("SESSION-SELFTEST: UDP 启动失败 —— %s\n", err.toLocal8Bit().constData());
        std::fflush(stdout);
        QCoreApplication::exit(2);
        return;
    }
    std::printf("SESSION-SELFTEST: 等 TI 出帧（真机推流，或 "
                "python tools/replay_dca.py <ti.bin> 重放），出帧后开始 %d 秒会话\n",
                sessionSelfTestSeconds_);
    std::fflush(stdout);
}

void LiteMainWindow::tickSessionSelfTest()
{
    if (!sessionSelfTest_) {
        return;
    }
    const qint64 now = QDateTime::currentMSecsSinceEpoch();
    if (!sessionSelfTestStarted_) {
        if (iwr_->stats().frames < 2) {
            if (now - sessionSelfTestStartMs_ > 30000) {
                std::printf("SESSION-SELFTEST: FAIL —— 30 秒内没有出帧（fake_dca.py 没起？）\n");
                std::fflush(stdout);
                sessionSelfTest_ = false;
                sessionSelfTestTimer_.stop();
                QCoreApplication::exit(3);
            }
            return;
        }
        // 会话只跑 TI 这一路：没有相机、没有华为串口。四路全关时靠 tiParams
        // 也能把会话窗口开起来（见 RecordingManager::start 的空内容检查），
        // 这样对齐引擎只启用 TI 一个通道，不会被"启用但没数据"的通道拖超时。
        RecordSaveOptions opt;
        opt.savePoints = false;
        opt.saveVideo = false;
        opt.saveRadar = false;
        opt.saveDepth = false;
        captureClickMs_ = now;
        recorder_->setClickTimestamp(now);
        recorder_->setTiParams(tiParamsIfJoining());
        if (!recorder_->start(sessionSelfTestSeconds_,
                              QStringList{QStringLiteral("session-selftest")}, opt)) {
            std::printf("SESSION-SELFTEST: FAIL —— 会话启动失败\n");
            std::fflush(stdout);
            sessionSelfTest_ = false;
            sessionSelfTestTimer_.stop();
            QCoreApplication::exit(3);
            return;
        }
        startIwrSessionRecording();
        sessionSelfTestStarted_ = true;
        std::printf("SESSION-SELFTEST: 会话已开 %d 秒，目录 %s\n", sessionSelfTestSeconds_,
                    recorder_->dirPath().toLocal8Bit().constData());
        std::fflush(stdout);
        return;
    }
    // 采集中途故意把主线程卡住一段时间：模拟现场"弹了个框/拖了一下窗口/切了
    // 分辨率"。三路采集都在自己的线程里，这段时间里 TI 的帧应当照收照落，
    // csv 的帧间隔不该出现空洞 —— 这就是"独立稳定"的判据。
    if (sessionSelfTestStallMs_ > 0 && !sessionSelfTestStallDone_
        && now - sessionSelfTestStartMs_ > sessionSelfTestSeconds_ * 1000LL / 3) {
        sessionSelfTestStallDone_ = true;
        std::printf("SESSION-SELFTEST: 故意卡住主线程 %d ms（模拟界面卡顿）\n",
                    sessionSelfTestStallMs_);
        std::fflush(stdout);
        QThread::msleep(static_cast<unsigned long>(sessionSelfTestStallMs_));
        std::printf("SESSION-SELFTEST: 主线程恢复\n");
        std::fflush(stdout);
        return;
    }
    if (now - sessionSelfTestStartMs_ > (sessionSelfTestSeconds_ + 40) * 1000LL) {
        std::printf("SESSION-SELFTEST: FAIL —— 会话迟迟没有收尾（写盘卡住？）\n");
        std::fflush(stdout);
        sessionSelfTest_ = false;
        sessionSelfTestTimer_.stop();
        QCoreApplication::exit(3);
    }
}

void LiteMainWindow::verifySessionSelfTest(const QString &sessionDir)
{
    sessionSelfTestTimer_.stop();
    const Iwr6843Params p = iwr_->params();
    const qint64 t0 = recorder_ ? recorder_->windowStartMs() : 0;
    bool ok = true;
    auto check = [&ok](bool cond, const char *what) {
        std::printf("  [%s] %s\n", cond ? " ok " : "FAIL", what);
        std::fflush(stdout);
        if (!cond) {
            ok = false;
        }
    };
    const QDir dir(sessionDir);
    std::printf("SESSION-SELFTEST: 会话目录 %s\n", sessionDir.toLocal8Bit().constData());

    // 1) 采集目录只留数据文件 + sync.csv：说明文件一个都不该出现
    const char *docs[] = {"metadata.json", "session.json", "ti_metadata.json",
                          "video_timestamps.csv", "depth_timestamps.csv",
                          "huawei_timestamps.csv", "ti_timestamps.csv",
                          "infrared_timestamps.csv"};
    for (const char *name : docs) {
        char what[128];
        std::snprintf(what, sizeof(what), "会话目录里没有 %s", name);
        check(!QFileInfo::exists(dir.filePath(QString::fromLatin1(name))), what);
    }
    check(t0 > 0, "t0 取自录制窗口起点（不再落 session.json）");

    // 2) ti.bin：帧数/字节数直接由文件大小与波形参数算出
    const qint64 adcSize = QFileInfo(dir.filePath(QStringLiteral("ti.bin"))).size();
    const qint64 tiFrames = p.frameBytes() > 0 ? adcSize / p.frameBytes() : 0;
    check(adcSize > 0 && tiFrames > 0 && adcSize == tiFrames * p.frameBytes(),
          "ti.bin 字节数 = 帧数 × 每帧字节（整帧、无残帧）");

    // 3) sync.csv：行数、基准、列义、逐行回算
    QVector<qint64> syncTs;
    QVector<qint64> syncOff;
    QVector<qint64> syncTiTs;
    QVector<qint64> syncTiErr;
    int syncRows = 0;
    QString refModality;
    int blankOk = 0;
    {
        QFile f(dir.filePath(QStringLiteral("sync.csv")));
        if (f.open(QIODevice::ReadOnly | QIODevice::Text)) {
            bool first = true;
            while (!f.atEnd()) {
                const QString line = QString::fromUtf8(f.readLine()).trimmed();
                if (line.isEmpty()) {
                    continue;
                }
                if (first) {
                    first = false;
                    check(line == QStringLiteral(
                              "pairIdx,refModality,tsMs,offsetMs,"
                              "videoTsMs,videoErrMs,depthTsMs,depthErrMs,"
                              "huaweiTsMs,huaweiErrMs,tiTsMs,tiErrMs,"
                              "infraredTsMs,infraredErrMs,maxAbsErrMs"),
                          "sync.csv 表头 = 对齐单元时刻 + 五路各自的时刻与误差");
                    continue;
                }
                const QStringList c = line.split(QLatin1Char(','));
                // 列序（0 起）：pairIdx(0) refModality(1) tsMs(2) offsetMs(3)
                //   video 4-5 / depth 6-7 / huawei 8-9 / ti 10-11 /
                //   infrared 12-13 / maxAbsErrMs(14)
                if (c.size() < 13) {
                    continue;
                }
                ++syncRows;
                if (refModality.isEmpty()) {
                    refModality = c.at(1);
                }
                syncTs.append(c.at(2).toLongLong());
                syncOff.append(c.at(3).toLongLong());
                syncTiTs.append(c.at(10).toLongLong());
                syncTiErr.append(c.at(11).toLongLong());
                // 本次只启用 TI：视频/深度/华为三组列必须同时留空
                if (c.at(4).isEmpty() && c.at(5).isEmpty() && c.at(6).isEmpty()
                    && c.at(7).isEmpty() && c.at(8).isEmpty() && c.at(9).isEmpty()) {
                    ++blankOk;
                }
            }
        }
    }
    check(syncRows > 0, "sync.csv 已生成且有对齐行");
    check(qint64(syncRows) == tiFrames, "sync.csv 行数 = ti.bin 帧数（第 i 行就是第 i 帧）");
    check(refModality == QStringLiteral("ti"), "基准模态 = ti（本次只有 TI 一路有数据）");
    check(blankOk == syncRows, "未启用的通道列全部留空（留空 ≠ 0）");

    bool offsetOk = !syncOff.isEmpty();
    bool tiErrOk = !syncTiErr.isEmpty();
    bool tiTsOk = !syncTiTs.isEmpty();
    for (int i = 0; i < syncRows; ++i) {
        if (syncOff.at(i) != syncTs.at(i) - t0) {
            offsetOk = false;
        }
        if (syncTiErr.at(i) != 0) {
            tiErrOk = false;
        }
        if (syncTiTs.at(i) != syncTs.at(i)) {
            tiTsOk = false;
        }
    }
    check(offsetOk, "每行 offsetMs = tsMs - t0");
    check(tiTsOk, "基准通道的 *TsMs 与 tsMs 一致（基准就是它自己）");
    check(tiErrOk, "基准通道自己的 *ErrMs 恒为 0");

    // 帧间隔：采集链被拖慢的话这里会冒成倍空洞
    qint64 maxGap = 0;
    bool mono = true;
    for (int i = 1; i < syncTs.size(); ++i) {
        const qint64 d = syncTs.at(i) - syncTs.at(i - 1);
        if (d <= 0) {
            mono = false;
        }
        maxGap = qMax(maxGap, d);
    }
    check(mono, "tsMs 严格递增");
    check(syncTs.size() < 2 || maxGap < 200, "帧间隔没有成倍空洞（主线程卡顿不影响采集）");
    if (!syncTs.isEmpty()) {
        std::printf("  文件 %d 帧，跨度 %lld ms，最大帧间隔 %lld ms，t0 偏移首 %lld / 末 %lld ms\n",
                    syncRows, static_cast<long long>(syncTs.last() - syncTs.first()),
                    static_cast<long long>(maxGap),
                    static_cast<long long>(syncOff.first()),
                    static_cast<long long>(syncOff.last()));
        std::fflush(stdout);
    }

    std::printf("SESSION-SELFTEST: %s\n", ok ? "PASS" : "FAIL");
    std::fflush(stdout);
    sessionSelfTest_ = false;
    QCoreApplication::exit(ok ? 0 : 4);
}

// ---------------------------------------------------------------------------
// 红外重复开关自测（--ir-reopen-selftest [秒]）：真机验证「关一次后再开」。
// 走 UI 同一条 start()/stop() 链路，不是 SDK 探针。
// ---------------------------------------------------------------------------
void LiteMainWindow::startInfraredReopenSelfTest(int seconds)
{
    if (!infrared_ || !IrCameraController::sdkAvailable() ||
            !IrCameraController::devicePresent()) {
        std::printf("IR-REOPEN-SELFTEST: SDK 或设备未就绪 —— %s\n",
                    qPrintable(IrCameraController::sdkStatusText()));
        QTimer::singleShot(0, this, []() { QCoreApplication::quit(); });
        return;
    }

    auto *frames = new int(0);   // 测试进程生命周期内有效
    connect(infrared_, &IrCameraController::frameReady, this,
            [frames](const IrFrame &) { ++(*frames); });

    const int ms = seconds * 1000;
    std::printf("IR-REOPEN-SELFTEST: 开流，首帧后每轮采集 %d 秒\n", seconds);
    infrared_->start();

    // 首次开流含 SDK 初始化与三条命令（约 1.5~2 s），等首帧到了再开始
    // 第 1 轮计时，否则短参数下第 1 轮 0 帧会误判；最多等 6 秒。
    auto *poll = new QTimer(this);
    auto *waitedMs = new int(0);
    connect(poll, &QTimer::timeout, this, [=]() mutable {
        *waitedMs += 100;
        if (*frames <= 0 && *waitedMs < 6000) {
            return;
        }
        poll->stop();
        std::printf("IR-REOPEN-SELFTEST: 首帧等待 %d ms\n", *waitedMs);
        const int r1start = *frames;

        QTimer::singleShot(ms, this, [this, frames, ms, seconds, r1start]() {
            const int r1 = *frames - r1start;
            std::printf("IR-REOPEN-SELFTEST: 第 1 轮帧数=%d -> 关闭\n", r1);
            infrared_->stop();
            const int atClose = *frames;

            QTimer::singleShot(1000, this, [this, frames, ms, seconds, r1, atClose]() {
                const int duringClose = *frames - atClose;
                std::printf("IR-REOPEN-SELFTEST: 关闭 1 秒内新增帧=%d（应为 0）\n", duringClose);
                std::printf("IR-REOPEN-SELFTEST: 第 2 轮开流 %d 秒\n", seconds);
                infrared_->start();
                const int beforeR2 = *frames;

                QTimer::singleShot(ms, this, [frames, r1, duringClose, beforeR2]() {
                    const int r2 = *frames - beforeR2;
                    const bool ok = r1 > 5 && r2 > 5 && duringClose == 0;
                    std::printf("IR-REOPEN-SELFTEST: 第 2 轮帧数=%d\n", r2);
                    std::printf("IR-REOPEN-SELFTEST: %s\n", ok ? "PASS" : "FAIL");
                    QCoreApplication::quit();
                });
            });
        });
    });
    poll->start(100);
}

// ---------------------------------------------------------------------------
// 红外热像单路自测（--ir-selftest [秒]）
// 需要真机（GUIDE mini212 / Mars，驱动已装）。验证：
//   开流 -> 出帧 -> 开一次只保存红外 -> 到时收尾 -> infrared.raw 字节数 =
//   sync.csv 行数 × 98304，15 列表头、infrared 列非空、maxAbsErrMs 自洽。
// ---------------------------------------------------------------------------
void LiteMainWindow::startInfraredSelfTest(int seconds)
{
    headless_ = true;
    irSelfTest_ = true;
    irSelfTestStarted_ = false;
    irSelfTestSeconds_ = seconds > 0 ? seconds : 4;
    irSelfTestStartMs_ = QDateTime::currentMSecsSinceEpoch();
    irSelfTestTimer_.start();

    if (!IrCameraController::sdkAvailable() || !IrCameraController::devicePresent()) {
        std::printf("IR-SELFTEST: 红外 SDK 或设备未就绪 —— %s\n",
                    IrCameraController::sdkStatusText().toLocal8Bit().constData());
        std::fflush(stdout);
        // 自测在 app.exec() 之前调用，直接 exit() 不生效 —— 排进事件循环
        QTimer::singleShot(0, this, []() { QCoreApplication::exit(2); });
        return;
    }
    infrared_->start();
    std::printf("IR-SELFTEST: 已开流，等首帧后开始 %d 秒采集\n", irSelfTestSeconds_);
    std::fflush(stdout);
}

void LiteMainWindow::tickInfraredSelfTest()
{
    if (!irSelfTest_ || irSelfTestStarted_) {
        return;
    }
    if (infraredFrames_ < 3) {
        // 超时未出帧
        if (QDateTime::currentMSecsSinceEpoch() - irSelfTestStartMs_ > 5000) {
            std::printf("IR-SELFTEST: 5 s 内未出帧，FAIL\n");
            std::fflush(stdout);
            irSelfTestTimer_.stop();
            infrared_->stop();
            QCoreApplication::exit(3);
        }
        return;
    }
    // 出帧稳定后，开一次只保存红外的采集
    irSelfTestStarted_ = true;
    RecordSaveOptions opt;
    opt.savePoints = false;
    opt.saveVideo = false;
    opt.saveRadar = false;
    opt.saveDepth = false;
    opt.videoFromCameraFrames = false;
    opt.saveInfrared = true;
    QStringList notes;
    notes.append(QStringLiteral("红外单路自测"));
    if (!recorder_->start(irSelfTestSeconds_, notes, opt)) {
        std::printf("IR-SELFTEST: recorder 启动失败，FAIL\n");
        std::fflush(stdout);
        irSelfTestTimer_.stop();
        QCoreApplication::exit(3);
    }
}

void LiteMainWindow::verifyInfraredSelfTest(const QString &sessionDir)
{
    irSelfTest_ = false;
    irSelfTestTimer_.stop();
    const QDir d(sessionDir);
    bool ok = true;
    auto check = [&ok](bool cond, const char *what) {
        std::printf("  [%s] %s\n", cond ? " ok " : "FAIL", what);
        std::fflush(stdout);
        if (!cond) {
            ok = false;
        }
    };
    std::printf("IR-SELFTEST: 核对 %s\n", sessionDir.toLocal8Bit().constData());

    // 显示链路：worker 已做行倒序 + AGC 伪彩，UI 侧应拿到 256×192 的图
    check(!lastInfraredImage_.isNull() && lastInfraredImage_.width() == 256
          && lastInfraredImage_.height() == 192,
          "红外伪彩图已生成（256×192，180° 旋转[行倒序+左右翻转] + AGC）");

    const qint64 frameBytes = 256 * 192 * 2;   // 98304
    const QFileInfo irInfo(d.filePath(QStringLiteral("infrared.raw")));
    check(irInfo.exists() && irInfo.size() > 0 && irInfo.size() % frameBytes == 0,
          "infrared.raw 存在且字节数 = 帧数 × 98304（定长帧）");
    const qint64 irFrames = frameBytes > 0 ? irInfo.size() / frameBytes : 0;
    check(irFrames > 0, "infrared.raw 至少有 1 帧");

    // 原始数据：偏置约 3600，且单帧动态 > 20 counts（不是全平）
    if (irFrames > 0) {
        QFile f(irInfo.filePath());
        if (f.open(QIODevice::ReadOnly)) {
            QByteArray first = f.read(int(frameBytes));
            f.close();
            const short *s = reinterpret_cast<const short *>(first.constData());
            short mn = s[0], mx = s[0];
            for (int i = 1; i < 256 * 192; ++i) {
                mn = std::min(mn, s[i]);
                mx = std::max(mx, s[i]);
            }
            std::printf("  首帧 int16 min=%d max=%d\n", mn, mx);
            check(mn > 1000 && mx > mn + 20, "红外原始值在合理范围且有动态（非全平）");
        }
    }

    // sync.csv：15 列表头、行数 = infrared 帧数、infrared 列非空、maxAbsErrMs 自洽
    int rows = 0, irFilled = 0, errOk = 0;
    bool headerOk = false;
    QFile csv(d.filePath(QStringLiteral("sync.csv")));
    if (csv.open(QIODevice::ReadOnly | QIODevice::Text)) {
        int li = 0;
        while (!csv.atEnd()) {
            const QByteArray line = csv.readLine().trimmed();
            if (line.isEmpty()) {
                continue;
            }
            if (li++ == 0) {
                headerOk = line == "pairIdx,refModality,tsMs,offsetMs,"
                                   "videoTsMs,videoErrMs,depthTsMs,depthErrMs,"
                                   "huaweiTsMs,huaweiErrMs,tiTsMs,tiErrMs,"
                                   "infraredTsMs,infraredErrMs,maxAbsErrMs";
                continue;
            }
            const QList<QByteArray> p = line.split(',');
            if (p.size() < 15) {
                continue;
            }
            ++rows;
            if (!p.at(12).isEmpty()) {
                ++irFilled;
            }
            // 本次只启用红外：误差绝对值的最大值应等于 maxAbsErrMs（最后一列）
            const qint64 err = p.at(13).toLongLong();
            const qint64 maxErr = p.last().toLongLong();
            if (std::llabs(err) <= maxErr) {
                ++errOk;
            }
        }
        csv.close();
    }
    check(headerOk, "sync.csv 表头 = 15 列（含 infrared 两列）");
    check(rows > 0 && qint64(rows) == irFrames, "sync.csv 行数 = infrared.raw 帧数");
    check(irFilled == rows, "每行 infraredTsMs 都非空（本次只启用红外）");
    check(errOk == rows, "每行 |infraredErrMs| ≤ maxAbsErrMs");

    std::printf("IR-SELFTEST: %s（%lld 帧）\n", ok ? "PASS" : "FAIL",
                static_cast<long long>(irFrames));
    std::fflush(stdout);
    infrared_->stop();
    QCoreApplication::exit(ok ? 0 : 5);
}

void LiteMainWindow::tickIwrSelfTest()
{
    if (!iwrSelfTest_) {
        return;
    }
    const qint64 now = QDateTime::currentMSecsSinceEpoch();
    if (iwrSelfTestPhase_ == 0) {
        if (iwr_->stats().frames >= 2) {
            iwrSelfTestPhase_ = 1;
            iwrSelfTestEndMs_ = now + qint64(iwrSelfTestSeconds_) * 1000;
            std::printf("IWR-SELFTEST: 已出帧，开始 %d 秒采样（当前 %lld 帧）\n",
                        iwrSelfTestSeconds_,
                        static_cast<long long>(iwr_->stats().frames));
            std::fflush(stdout);
        } else if (!iwr_->isRunning()) {
            // CLI 无回应 / DCA 命令被拒时会立刻 teardown，这时候不用再等 25 秒；
            // 具体原因在上面几行日志里（比如 "CLI 无回应" 就是 XDS110 卡死，要断电复位）
            std::printf("IWR-SELFTEST: FAIL —— 采集已提前停止，原因见上一条日志\n");
            std::fflush(stdout);
            iwrSelfTest_ = false;
            iwrSelfTestTimer_.stop();
            QCoreApplication::exit(3);
        } else if (now - iwrSelfTestStartMs_ > 25000) {
            std::printf("IWR-SELFTEST: FAIL —— 25 秒内没有出帧"
                        "（检查 DCA1000 供电/网线、192.168.33.30、sensorStart 是否 Done）\n");
            std::fflush(stdout);
            iwrSelfTest_ = false;
            iwrSelfTestTimer_.stop();
            QCoreApplication::exit(3);
        }
        return;
    }
    if (iwrSelfTestPhase_ == 1 && now >= iwrSelfTestEndMs_) {
        iwrSelfTestPhase_ = 2;
        std::printf("IWR-SELFTEST: 采样结束，收尾（RECORD_STOP + 关文件）\n");
        std::fflush(stdout);
        iwr_->stop();
        if (iwrRecorder_->isRecording()) {
            QJsonObject meta = iwr_->params().toJson();
            meta["stopReason"] = QStringLiteral("selftest");
            iwrRecorder_->finish(meta);
        }
        return;
    }
    if (iwrSelfTestPhase_ == 2 && now - iwrSelfTestEndMs_ > 20000) {
        std::printf("IWR-SELFTEST: FAIL —— 收尾超过 20 秒没有完成（写盘卡住？）\n");
        std::fflush(stdout);
        iwrSelfTest_ = false;
        iwrSelfTestTimer_.stop();
        QCoreApplication::exit(3);
    }
}

void LiteMainWindow::verifyIwrSelfTest(const QString &dirPath, int frames, qint64 bytes)
{
    iwrSelfTestTimer_.stop();
    const Iwr6843Params p = iwr_->params();
    const Iwr6843Stats st = iwr_->stats();
    const double periodMs = p.framePeriodMs > 0 ? p.framePeriodMs : 50.0;
    const int expected = int(iwrSelfTestSeconds_ * 1000.0 / periodMs);

    const qint64 adcSize = QFileInfo(QDir(dirPath).filePath(QStringLiteral("ti.bin"))).size();
    // 独立落盘只留 ti.bin：不再写 ti_timestamps.csv / ti_metadata.json。
    const bool noDocs = !QFileInfo::exists(QDir(dirPath).filePath(QStringLiteral("ti_timestamps.csv")))
                        && !QFileInfo::exists(QDir(dirPath).filePath(QStringLiteral("ti_metadata.json")));
    const bool sizeOk = adcSize == qint64(frames) * p.frameBytes();
    const bool countOk = frames >= int(expected * 0.8);
    // RD 图不该是全黑：用 worker 直接上报的最强单元。不从像素反推颜色，因为
    // jet 彩在高亮端饱和，r+g+b 的最大值不在峰值处（实测能把第 76 行读成第 73 行）。
    const int peakX = iwrPeakX_;
    const int peakY = iwrPeakY_;
    const bool rdOk = iwrRdFrames_ > 0 && iwrPeakDb_ > 6.0;
    // 用 tools/fake_dca.py 灌合成数据时，可以在环境变量里写明亮点应该在哪，
    // 这样就顺带验证了「距离/多普勒的符号方向」有没有摆对（镜像是最容易犯又
    // 最不容易看出来的一种错）。没有硬件时这是唯一的自动判据。
    bool expectOk = true;
    QString expectText = QStringLiteral("未指定");
    const QByteArray expectEnv = qgetenv("IWR_EXPECT_PEAK");
    if (!expectEnv.isEmpty()) {
        const QStringList parts = QString::fromLatin1(expectEnv).split(QLatin1Char(','));
        if (parts.size() == 2) {
            const int ex = parts.at(0).trimmed().toInt();
            const int ey = parts.at(1).trimmed().toInt();
            expectOk = qAbs(peakX - ex) <= 1 && qAbs(peakY - ey) <= 1;
            expectText = QStringLiteral("expect=(%1,%2) actual=(%3,%4) delta=(%5,%6)")
                             .arg(ex).arg(ey).arg(peakX).arg(peakY)
                             .arg(peakX - ex).arg(peakY - ey);
        }
    }
    const bool ok = sizeOk && noDocs && countOk && rdOk && expectOk && frames > 0;

    std::printf("IWR-SELFTEST: %s\n", dirPath.toLocal8Bit().constData());
    std::printf("IWR-SELFTEST: 帧 %d（期望约 %d）  字节 %lld（每帧 %lld，文件 %lld）  "
                "无说明文件=%d  RD 出图 %lld\n",
                frames, expected,
                static_cast<long long>(bytes),
                static_cast<long long>(p.frameBytes()),
                static_cast<long long>(adcSize),
                noDocs ? 1 : 0,
                static_cast<long long>(iwrRdFrames_));
    std::printf("IWR-SELFTEST: RD 最强单元 (%d,%d) %.1f dB（距离×多普勒，零速在第 %d 行）"
                "  检出=%s\n",
                peakX, peakY, iwrPeakDb_, p.rdVelocityBins() / 2,
                iwrPeakDetected_ ? "是" : "否（与噪声中值相近）");
    std::printf("IWR-SELFTEST: 字节数一致=%d  无说明文件=%d  帧数达标=%d  RD 出图=%d  "
                "DCA 包 %lld 丢包 %lld  对齐 %d\n",
                sizeOk ? 1 : 0, noDocs ? 1 : 0, countOk ? 1 : 0, rdOk ? 1 : 0,
                static_cast<long long>(st.packets),
                static_cast<long long>(st.lost),
                st.offsetSamples);
    std::printf("IWR-SELFTEST: 亮点位置校验 %s（%s）\n",
                expectOk ? "PASS" : "FAIL", expectText.toStdString().c_str());
    std::printf("IWR-SELFTEST: %s\n", ok ? "PASS" : "FAIL");
    // 想把最后一帧 RD 存成图看（写报告/对比不同配置）时设 IWR_RD_DUMP=<路径>
    const QByteArray dumpPath = qgetenv("IWR_RD_DUMP");
    if (!dumpPath.isEmpty() && !lastIwrRdImage_.isNull()) {
        if (lastIwrRdImage_.save(QString::fromLocal8Bit(dumpPath), "PNG")) {
            std::printf("IWR-SELFTEST: RD 图已存 %s\n", dumpPath.constData());
        } else {
            std::printf("IWR-SELFTEST: RD 图保存失败 %s\n", dumpPath.constData());
        }
    }
    std::fflush(stdout);
    iwrSelfTest_ = false;
    QCoreApplication::exit(ok ? 0 : 1);
}
