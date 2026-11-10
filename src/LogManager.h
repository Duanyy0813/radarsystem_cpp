#pragma once

#include <QByteArray>
#include <QFile>
#include <QMutex>
#include <QObject>
#include <QString>

// 一次运行一个日志文件：<exe目录>/logs/RadarLog_yyyy_MM_dd_HH_mm_ss.txt
//
// 设计要点：
//   * write() 可在任意线程调用（内部互斥），文件写入与 UI 显示解耦；
//   * 每次写入立即 flush，程序崩溃时最多丢最后一条，不会丢掉整段运行记录；
//   * 单文件超过上限后停止写入并在文件末尾留一条说明，避免把磁盘写满；
//   * 启动时清理旧日志，只保留最近 keep 个，防止长期运行堆积；
//   * 串口原始字节默认不记录（256000 baud 约 25 KB/s），需要排查链路时
//     用命令行参数 --log-serial 打开，格式为带方向标记的十六进制。
class LogManager : public QObject
{
    Q_OBJECT

public:
    static LogManager &instance();

    // dir 为空时用 <exe目录>/logs；目录不可写时回退到系统 AppData 目录。
    bool open(const QString &dir = QString());
    void close();

    QString filePath() const;
    bool isOpen() const;

    void setMaxBytes(qint64 bytes) { maxBytes_ = bytes; }
    void setRawSerialEnabled(bool enabled) { rawSerial_ = enabled; }
    bool rawSerialEnabled() const { return rawSerial_; }

    // category: APP / CFG / PARSER / QT / TX / RX
    // toUi=false 用于 Qt 内部消息，避免高频警告刷满界面。
    void write(const QString &category, const QString &text, bool toUi = true);

    // 仅在 rawSerial_ 打开时记录，逐个字节打印会把日志撑得很大。
    void writeHex(const QString &direction, const QByteArray &data);

signals:
    void lineWritten(const QString &category, const QString &text);

private:
    explicit LogManager(QObject *parent = nullptr);
    ~LogManager() override;

    void writeLocked(const QString &category, const QString &text);
    void pruneOldLogs(const QString &dir, int keep);
    static QString timestamp();

    mutable QMutex mutex_;
    QFile file_;
    QString path_;
    qint64 maxBytes_ = 128LL * 1024 * 1024;
    bool rawSerial_ = false;
    bool sizeExceeded_ = false;
};
