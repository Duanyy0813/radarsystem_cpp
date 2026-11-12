#include "LogManager.h"

#include "AppPaths.h"

#include <QCoreApplication>
#include <QDateTime>
#include <QDir>
#include <QFileInfo>
#include <QStandardPaths>
#include <QtGlobal>

#include <cstdio>

namespace
{
constexpr int kKeepLogFiles = 30;

QString lineFor(const QString &category, const QString &text)
{
    const QString ts = QDateTime::currentDateTime().toString(QStringLiteral("yyyy-MM-dd HH:mm:ss.zzz"));
    return QStringLiteral("[%1] [%2] %3").arg(ts, category, text);
}
} // namespace

LogManager &LogManager::instance()
{
    static LogManager manager;
    return manager;
}

LogManager::LogManager(QObject *parent)
    : QObject(parent)
{
}

LogManager::~LogManager()
{
    close();
}

QString LogManager::timestamp()
{
    return QDateTime::currentDateTime().toString(QStringLiteral("yyyy-MM-dd HH:mm:ss.zzz"));
}

QString LogManager::filePath() const
{
    QMutexLocker lock(&mutex_);
    return path_;
}

bool LogManager::isOpen() const
{
    QMutexLocker lock(&mutex_);
    return file_.isOpen();
}

bool LogManager::open(const QString &dir)
{
    QMutexLocker lock(&mutex_);

    if (file_.isOpen()) {
        file_.close();
    }

    QStringList candidates;
    if (!dir.isEmpty()) {
        candidates << dir;
    } else {
        // 发布包里主程序在 bin/、包根由启动器经 RADAR_APP_ROOT 指定，日志要落在包根
        candidates << QDir(AppPaths::rootDir()).filePath(QStringLiteral("logs"));
        const QString appData = QStandardPaths::writableLocation(QStandardPaths::AppDataLocation);
        if (!appData.isEmpty()) {
            candidates << QDir(appData).filePath(QStringLiteral("logs"));
        }
        // exe 目录不可写时（例如装在 Program Files），退到临时目录也要留下记录
        candidates << QDir(QDir::tempPath()).filePath(QStringLiteral("RadarSystem_logs"));
    }

    for (const QString &dirPath : candidates) {
        if (!QDir().mkpath(dirPath)) {
            continue;
        }
        const QString name = QStringLiteral("RadarLog_%1.txt")
                                 .arg(QDateTime::currentDateTime().toString(QStringLiteral("yyyy_MM_dd_HH_mm_ss")));
        const QString fullPath = QDir(dirPath).filePath(name);

        file_.setFileName(fullPath);
        if (!file_.open(QIODevice::WriteOnly | QIODevice::Truncate | QIODevice::Text)) {
            continue;
        }

        path_ = fullPath;
        sizeExceeded_ = false;
        pruneOldLogs(dirPath, kKeepLogFiles);

        const QString header = QStringLiteral(
            "===== RadarSystem run log =====\n"
            "started   : %1\n"
            "exe       : %2\n"
            "qt        : %3\n"
            "args      : %4\n"
            "raw serial: %5\n"
            "===============================\n")
            .arg(timestamp(),
                 QCoreApplication::applicationFilePath(),
                 QString::fromLatin1(qVersion()),
                 QCoreApplication::arguments().join(QLatin1Char(' ')),
                 rawSerial_ ? QStringLiteral("on") : QStringLiteral("off"));
        file_.write(header.toUtf8());
        file_.flush();
        return true;
    }

    path_.clear();
    return false;
}

void LogManager::close()
{
    QMutexLocker lock(&mutex_);
    if (file_.isOpen()) {
        file_.write(lineFor(QStringLiteral("APP"), QStringLiteral("日志结束")).toUtf8() + '\n');
        file_.flush();
        file_.close();
    }
}

void LogManager::write(const QString &category, const QString &text, bool toUi)
{
    {
        QMutexLocker lock(&mutex_);
        writeLocked(category, text);
    }
    // 在锁外发信号：槽里如果再调 write() 不会自锁。
    if (toUi) {
        emit lineWritten(category, text);
    }
}

void LogManager::writeLocked(const QString &category, const QString &text)
{
    if (!file_.isOpen() || sizeExceeded_) {
        return;
    }

    if (maxBytes_ > 0 && file_.size() >= maxBytes_) {
        sizeExceeded_ = true;
        const QString note = lineFor(QStringLiteral("APP"),
                                     QStringLiteral("日志已达 %1 MB 上限，本次运行后续内容不再写入")
                                         .arg(maxBytes_ / (1024 * 1024)));
        file_.write(note.toUtf8() + '\n');
        file_.flush();
        return;
    }

    file_.write(lineFor(category, text).toUtf8() + '\n');
    // 逐条 flush：日志量是每秒几条，代价可忽略，换来崩溃时不丢记录。
    file_.flush();
}

void LogManager::writeHex(const QString &direction, const QByteArray &data)
{
    if (data.isEmpty()) {
        return;
    }

    QMutexLocker lock(&mutex_);
    if (!rawSerial_ || !file_.isOpen() || sizeExceeded_) {
        return;
    }

    // 每行 32 字节，太长的一帧分多行，方便和抓包工具对照
    constexpr int kPerLine = 32;
    for (int offset = 0; offset < data.size(); offset += kPerLine) {
        const QByteArray chunk = data.mid(offset, kPerLine);
        const QString hex = QString::fromLatin1(chunk.toHex(' ').toUpper());
        writeLocked(direction,
                    QStringLiteral("%1 (+%2) %3")
                        .arg(direction == QStringLiteral("RX") ? QStringLiteral("收") : QStringLiteral("发"))
                        .arg(offset)
                        .arg(hex));
    }
}

void LogManager::pruneOldLogs(const QString &dir, int keep)
{
    if (keep <= 0) {
        return;
    }
    QDir d(dir);
    const QFileInfoList files = d.entryInfoList({QStringLiteral("RadarLog_*.txt")},
                                                QDir::Files,
                                                QDir::Time | QDir::Reversed); // 最旧的在前
    const int removeCount = files.size() - keep;
    for (int i = 0; i < removeCount; ++i) {
        // 只删本程序生成的、且不是当前正在写的文件
        if (files.at(i).absoluteFilePath() == path_) {
            continue;
        }
        QFile::remove(files.at(i).absoluteFilePath());
    }
}
