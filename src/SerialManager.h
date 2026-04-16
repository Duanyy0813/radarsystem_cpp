#pragma once

#include <QObject>
#include <QSerialPort>

class SerialManager : public QObject
{
    Q_OBJECT

public:
    explicit SerialManager(QObject *parent = nullptr);

    bool open(const QString &portName, qint32 baudRate, QString *errorMessage = nullptr);
    void close();
    bool isOpen() const;
    bool sendLine(const QString &line, QString *errorMessage = nullptr);
    bool sendBytes(const QByteArray &data, QString *errorMessage = nullptr);

signals:
    void dataReceived(const QByteArray &data);
    void serialError(const QString &errorText);
    void stateChanged(bool opened);

private slots:
    void onReadyRead();
    void onErrorOccurred(QSerialPort::SerialPortError error);

private:
    QSerialPort serial_;
};
