#include "SerialManager.h"

SerialManager::SerialManager(QObject *parent)
    : QObject(parent)
{
    connect(&serial_, &QSerialPort::readyRead, this, &SerialManager::onReadyRead);
    connect(&serial_, &QSerialPort::errorOccurred, this, &SerialManager::onErrorOccurred);
}

bool SerialManager::open(const QString &portName, qint32 baudRate, QString *errorMessage)
{
    if (serial_.isOpen()) {
        serial_.close();
    }

    serial_.setPortName(portName);
    serial_.setBaudRate(baudRate);
    serial_.setDataBits(QSerialPort::Data8);
    serial_.setParity(QSerialPort::NoParity);
    serial_.setStopBits(QSerialPort::OneStop);
    serial_.setFlowControl(QSerialPort::NoFlowControl);

    if (!serial_.open(QIODevice::ReadWrite)) {
        if (errorMessage) {
            *errorMessage = serial_.errorString();
        }
        return false;
    }

    emit stateChanged(true);
    return true;
}

void SerialManager::close()
{
    if (!serial_.isOpen()) {
        return;
    }
    serial_.close();
    emit stateChanged(false);
}

bool SerialManager::isOpen() const
{
    return serial_.isOpen();
}

bool SerialManager::sendLine(const QString &line, QString *errorMessage)
{
    if (!serial_.isOpen()) {
        if (errorMessage) {
            *errorMessage = QStringLiteral("Serial port is not open");
        }
        return false;
    }

    QByteArray bytes = line.toUtf8();
    if (!bytes.endsWith('\n')) {
        bytes.append('\n');
    }

    const qint64 written = serial_.write(bytes);
    if (written < 0) {
        if (errorMessage) {
            *errorMessage = serial_.errorString();
        }
        return false;
    }
    return true;
}

bool SerialManager::sendBytes(const QByteArray &data, QString *errorMessage)
{
    if (!serial_.isOpen()) {
        if (errorMessage) {
            *errorMessage = QStringLiteral("Serial port is not open");
        }
        return false;
    }

    const qint64 written = serial_.write(data);
    if (written < 0) {
        if (errorMessage) {
            *errorMessage = serial_.errorString();
        }
        return false;
    }
    return true;
}

void SerialManager::onReadyRead()
{
    const QByteArray data = serial_.readAll();
    if (!data.isEmpty()) {
        emit dataReceived(data);
    }
}

void SerialManager::onErrorOccurred(QSerialPort::SerialPortError error)
{
    if (error == QSerialPort::NoError) {
        return;
    }
    emit serialError(serial_.errorString());
}
