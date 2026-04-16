#pragma once

#include <QByteArray>
#include <QMutex>
#include <QMutexLocker>

class DataBuffer
{
public:
    void append(const QByteArray &data)
    {
        QMutexLocker locker(&mutex_);
        buffer_.append(data);
    }

    QByteArray takeAll()
    {
        QMutexLocker locker(&mutex_);
        QByteArray out = buffer_;
        buffer_.clear();
        return out;
    }

private:
    QByteArray buffer_;
    QMutex mutex_;
};
