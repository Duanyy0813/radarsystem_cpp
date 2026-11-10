#include <QApplication>
#include <QDateTime>

#include <cstdio>

#include "LogManager.h"
#include "MainWindow.h"

namespace
{
// 把 Qt 自己的 qDebug/qInfo/qWarning 也收进同一个日志文件：ProcessingWorker
// 里那些 "invalid frame" 之类的警告原本只出现在控制台，出问题时抓不到。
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
    QCoreApplication::setApplicationName(QStringLiteral("RadarSystem"));
    QCoreApplication::setApplicationVersion(QStringLiteral("1.0"));

    const QStringList args = QCoreApplication::arguments();
    LogManager &logger = LogManager::instance();
    // 串口原始字节默认不记（256000 baud 约 25 KB/s，一小时近百 MB）。
    // 需要对着抓包排查命令/帧格式时，用 --log-serial 启动。
    logger.setRawSerialEnabled(args.contains(QStringLiteral("--log-serial")));
    const bool logOpened = logger.open();

    qInstallMessageHandler(logMessageHandler);

    if (logOpened) {
        logger.write(QStringLiteral("APP"),
                     QStringLiteral("日志文件: %1").arg(logger.filePath()));
        if (logger.rawSerialEnabled()) {
            logger.write(QStringLiteral("APP"),
                         QStringLiteral("串口原始收发记录已开启（--log-serial），日志体积会明显增大"));
        }
    }

    MainWindow window;
    window.show();
    const int rc = app.exec();

    logger.write(QStringLiteral("APP"), QStringLiteral("程序退出，返回码 %1").arg(rc));
    qInstallMessageHandler(nullptr);
    logger.close();
    return rc;
}
