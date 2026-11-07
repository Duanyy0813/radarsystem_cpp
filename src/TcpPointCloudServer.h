#pragma once

#include <QObject>
#include <QHostAddress>
#include <QList>

#include "PointCloudTypes.h"

class QTcpServer;
class QTcpSocket;

class TcpPointCloudServer : public QObject
{
    Q_OBJECT

public:
    explicit TcpPointCloudServer(QObject *parent = nullptr);
    ~TcpPointCloudServer() override;

public slots:
    void startListening(quint16 port);
    void stop();
    void broadcastFrame(const PointCloudFrame &frame);

signals:
    void statusChanged(bool listening, quint16 port, int clientCount, const QString &lastError);
    void logMessage(const QString &message);
    void frameSent(qint64 sequence);

private slots:
    void onNewConnection();
    void onClientDisconnected();

private:
    QByteArray serializeFrame(const PointCloudFrame &frame) const;
    void removeClient(QTcpSocket *client);
    static double round2(double v){ return qRound64(v * 100.0) / 100.0; }
    QTcpServer *server_ = nullptr;
    QList<QTcpSocket *> clients_;
    QString lastError_;
    quint16 listeningPort_ = 0;
};
