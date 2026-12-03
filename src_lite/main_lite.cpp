#include <QApplication>
#include <QDateTime>

#include <cstdio>

#include "LiteMainWindow.h"
#include "LogManager.h"

namespace
{
// 把 Qt 自己的 qDebug/qInfo/qWarning 也收进同一个日志文件，
// 否则解析器那类 "invalid frame" 警告只出现在控制台，现场抓不到
void logMessageHandler(QtMsgType type, const QMessageLogContext &, const QString &msg)
{
    const char *category = "QT";
    switch (type) {
    case QtDebugMsg:
        category = "DEBUG";
        break;
    case QtInfoMsg:
        category = "INFO";
        break;
    case QtWarningMsg:
        category = "WARN";
        break;
    case QtCriticalMsg:
        category = "CRIT";
        break;
    case QtFatalMsg:
        category = "FATAL";
        break;
    }

    // toUi=false：Qt 内部消息不往界面刷，界面上只显示业务流程日志
    LogManager::instance().write(QString::fromLatin1(category), msg, false);
    std::fprintf(stderr, "%s\n", msg.toLocal8Bit().constData());

    if (type == QtFatalMsg) {
        std::fflush(stderr);
        LogManager::instance().close();
        std::abort();
    }
}
} // namespace

int main(int argc, char *argv[])
{
    QApplication app(argc, argv);
    // QSettings 需要组织名：只设 applicationName 时 Qt 拒绝落盘（status=AccessError、
    // fileName 为空），界面设置（窗口几何、端口、RD 显示范围）全都记不住。
    // 组织名与程序名相同，落到 HKCU\Software\RadarSystemLite\RadarSystemLite，
    // 与旧版本留下的注册表键同一条路径。
    QCoreApplication::setOrganizationName(QStringLiteral("RadarSystemLite"));
    QCoreApplication::setApplicationName(QStringLiteral("RadarSystemLite"));
    QCoreApplication::setApplicationVersion(QStringLiteral("1.0"));

    const QStringList args = QCoreApplication::arguments();
    LogManager &logger = LogManager::instance();
    // 串口原始字节默认不记（推流 10+ MB/s，一小时就是几十 GB），
    // 需要对着抓包排查命令/帧格式时用 --log-serial 打开
    logger.setRawSerialEnabled(args.contains(QStringLiteral("--log-serial")));
    const bool logOpened = logger.open();

    qInstallMessageHandler(logMessageHandler);

    if (logOpened) {
        logger.write(QStringLiteral("APP"),
                     QStringLiteral("日志文件: %1").arg(logger.filePath()));
    }

    LiteMainWindow window;
    window.show();

    // 无人值守自测：--selftest <raw.dat> [采集秒数]
    // 不需要雷达和摄像头，用录制文件走完整链路并校验落盘结果
    const int selfTestIdx = args.indexOf(QStringLiteral("--selftest"));
    // 多模态在线对齐自测：--align-selftest <raw.dat> [采集秒数]
    // RealSense 双流 + 华为回放 + TI 只听回放同时录一次，校验「只写对齐帧」
    const int alignIdx = args.indexOf(QStringLiteral("--align-selftest"));
    if (alignIdx >= 0 && alignIdx + 1 < args.size()) {
        const int seconds = (alignIdx + 2 < args.size()) ? args.at(alignIdx + 2).toInt() : 6;
        window.startAlignSelfTest(args.at(alignIdx + 1), seconds > 0 ? seconds : 6);
    } else if (selfTestIdx >= 0 && selfTestIdx + 1 < args.size()) {
        const int seconds = (selfTestIdx + 2 < args.size()) ? args.at(selfTestIdx + 2).toInt() : 3;
        window.startSelfTest(args.at(selfTestIdx + 1), seconds > 0 ? seconds : 3);
    } else {
        // 红外单路自测：--ir-selftest [秒数]，需要 GUIDE mini212 / Mars 真机。
        // 开流出帧 -> 录 infrared.raw -> 核对字节数/帧数/sync.csv 17 列表头。
        const int irIdx = args.indexOf(QStringLiteral("--ir-selftest"));
        if (irIdx >= 0) {
            const int seconds = (irIdx + 1 < args.size()) ? args.at(irIdx + 1).toInt() : 4;
            window.startInfraredSelfTest(seconds > 0 ? seconds : 4);
        }
        // SkyRely 点云单路自测：--sky-selftest [秒数] [COMx]
        // 真机开点云 -> 只保存点云采一段 -> 核对 skyrely.dat 与 17 列 sync.csv。
        const int skyIdx = args.indexOf(QStringLiteral("--sky-selftest"));
        if (skyIdx >= 0) {
            const int seconds = (skyIdx + 1 < args.size()) ? args.at(skyIdx + 1).toInt() : 4;
            const QString port = (skyIdx + 2 < args.size()) ? args.at(skyIdx + 2) : QString();
            window.startSkyRelySelfTest(seconds > 0 ? seconds : 4, port);
        }
        // 红外重复开关自测：--ir-reopen-selftest [每轮秒数]，同一进程内
        // 开->关->开，验证「关一次后再开」故障已修复。
        const int irReopenIdx = args.indexOf(QStringLiteral("--ir-reopen-selftest"));
        if (irReopenIdx >= 0) {
            const int seconds = (irReopenIdx + 1 < args.size())
                                    ? args.at(irReopenIdx + 1).toInt() : 2;
            window.startInfraredReopenSelfTest(seconds > 0 ? seconds : 2);
        }
        // 采集文件夹回放自测：--replay-selftest <会话目录> [秒]
        // 按 sync.csv 时间轴回放目录里已保存的全部通道，不需要任何真机
        const int replayIdx = args.indexOf(QStringLiteral("--replay-selftest"));
        if (replayIdx >= 0 && replayIdx + 1 < args.size()) {
            const int seconds = (replayIdx + 2 < args.size())
                                    ? args.at(replayIdx + 2).toInt() : 4;
            window.startFolderReplaySelfTest(args.at(replayIdx + 1),
                                             seconds > 0 ? seconds : 4);
        }
        // 真机自测：--rs-selftest [秒数]，需要插着 RealSense，验证 RGB + 深度
        // 两路出图，video.avi 帧号与 depth.raw 帧号、sync.csv 行号严格一一对应。
        const int rsIdx = args.indexOf(QStringLiteral("--rs-selftest"));
        if (rsIdx >= 0) {
            const int seconds = (rsIdx + 1 < args.size()) ? args.at(rsIdx + 1).toInt() : 3;
            window.startRealSenseSelfTest(seconds > 0 ? seconds : 3);
        }
        // 负载自测：--rs-load-selftest <raw.dat> [秒数]
        // 相机双流 + 雷达数据回放同时跑，验证两者共存时的帧率
        const int loadIdx = args.indexOf(QStringLiteral("--rs-load-selftest"));
        if (loadIdx >= 0 && loadIdx + 1 < args.size()) {
            const int seconds = (loadIdx + 2 < args.size()) ? args.at(loadIdx + 2).toInt() : 10;
            window.startLoadSelfTest(args.at(loadIdx + 1), seconds > 0 ? seconds : 10);
        }
        // 真机共存自测：--rs-serial-selftest <COMx> [秒数]
        // 真实雷达推流 + 相机双流，这条是"卡顿"问题的验收用例
        const int serIdx = args.indexOf(QStringLiteral("--rs-serial-selftest"));
        if (serIdx >= 0 && serIdx + 1 < args.size()) {
            const int seconds = (serIdx + 2 < args.size()) ? args.at(serIdx + 2).toInt() : 15;
            window.startSerialLoadSelfTest(args.at(serIdx + 1), seconds > 0 ? seconds : 15);
        }
        // IWR6843 真机自测：--iwr-selftest [秒数]
        // 配雷达 -> 启动 DCA1000 -> 收 N 秒原始 ADC -> 核对落盘字节数/行数/RD 出图
        const int iwrIdx = args.indexOf(QStringLiteral("--iwr-selftest"));
        if (iwrIdx >= 0) {
            const int seconds = (iwrIdx + 1 < args.size()) ? args.at(iwrIdx + 1).toInt() : 8;
            window.startIwr6843SelfTest(seconds > 0 ? seconds : 8);
        }
        // 只听模式自测：--iwr-listen [秒数]，不碰雷达与 DCA，只收 UDP；
        // 配 tools/fake_dca.py 的合成数据验证组帧/对齐/RD/落盘
        const int listenIdx = args.indexOf(QStringLiteral("--iwr-listen"));
        if (listenIdx >= 0) {
            const int seconds = (listenIdx + 1 < args.size()) ? args.at(listenIdx + 1).toInt() : 6;
            window.startIwrListenSelfTest(seconds > 0 ? seconds : 6);
        }
        // 四路会话自测：--session-selftest [秒数] [卡顿毫秒]，同样用 fake_dca.py
        // 的合成数据，但走一遍「开始采集 -> 四路会话目录 -> 自动收尾」，核对 TI
        // 是否落在同一目录、csv 的 offsetMs 是否以录制窗口起点 t0 为基准。
        // 第二个参数给定时，中途故意把主线程卡住这么久，验证界面卡顿不影响采集。
        const int sessIdx = args.indexOf(QStringLiteral("--session-selftest"));
        if (sessIdx >= 0) {
            const int seconds = (sessIdx + 1 < args.size()) ? args.at(sessIdx + 1).toInt() : 6;
            const int stallMs = (sessIdx + 2 < args.size()) ? args.at(sessIdx + 2).toInt() : 0;
            window.startSessionSelfTest(seconds > 0 ? seconds : 6, stallMs);
        }
    }

    const int rc = app.exec();

    logger.write(QStringLiteral("APP"), QStringLiteral("程序退出，返回码 %1").arg(rc));
    qInstallMessageHandler(nullptr);
    logger.close();
    return rc;
}
