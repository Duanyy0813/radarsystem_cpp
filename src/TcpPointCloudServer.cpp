#include "TcpPointCloudServer.h"

#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonObject>
#include <QTcpServer>
#include <QTcpSocket>

TcpPointCloudServer::TcpPointCloudServer(QObject *parent)
    : QObject(parent)
    , server_(new QTcpServer(this))
{
    connect(server_, &QTcpServer::newConnection, this, &TcpPointCloudServer::onNewConnection);
}

TcpPointCloudServer::~TcpPointCloudServer()
{
    stop();
}

void TcpPointCloudServer::startListening(quint16 port)
{
    if (server_->isListening()) {
        if (listeningPort_ == port) {
            emit statusChanged(true, listeningPort_, clients_.size(), lastError_);
            return;
        }
        stop();
    }

    if (!server_->listen(QHostAddress::Any, port)) {
        lastError_ = server_->errorString();
        listeningPort_ = 0;
        emit logMessage(QStringLiteral("[TCP] 监听失败: %1").arg(lastError_));
        emit statusChanged(false, listeningPort_, clients_.size(), lastError_);
        return;
    }

    lastError_.clear();
    listeningPort_ = server_->serverPort();
    emit logMessage(QStringLiteral("[TCP] 点云服务已启动，监听端口 %1").arg(listeningPort_));
    emit statusChanged(true, listeningPort_, clients_.size(), lastError_);
}

void TcpPointCloudServer::stop()
{
    const QList<QTcpSocket *> clients = clients_;
    for (QTcpSocket *client : clients) {
        if (!client) {
            continue;
        }
        client->disconnect(this);
        client->disconnectFromHost();
        client->deleteLater();
    }
    clients_.clear();

    if (server_->isListening()) {
        emit logMessage(QStringLiteral("[TCP] 点云服务已停止"));
        server_->close();
    }
    listeningPort_ = 0;
    emit statusChanged(false, listeningPort_, clients_.size(), lastError_);
}

void TcpPointCloudServer::broadcastFrame(const PointCloudFrame &frame)
{
    if (clients_.isEmpty()) {
        return;
    }

    const QByteArray payload = serializeFrame(frame);
    QList<QTcpSocket *> disconnected;
    const QList<QTcpSocket *> clients = clients_;
    for (QTcpSocket *client : clients) {
        if (!client || client->state() != QAbstractSocket::ConnectedState) {
            disconnected.push_back(client);
            continue;
        }

        const qint64 written = client->write(payload);
        if (written != payload.size()) {
            emit logMessage(QStringLiteral("[TCP] 发送失败，客户端将被移除: %1").arg(client->errorString()));
            disconnected.push_back(client);
        }
    }

    if (disconnected.size() < clients.size()) {
        emit frameSent(frame.sequence);
    }

    for (QTcpSocket *client : disconnected) {
        removeClient(client);
    }
}

void TcpPointCloudServer::onNewConnection()
{
    while (server_->hasPendingConnections()) {
        QTcpSocket *client = server_->nextPendingConnection();
        if (!client) {
            continue;
        }

        clients_.push_back(client);
        connect(client, &QTcpSocket::disconnected, this, &TcpPointCloudServer::onClientDisconnected);
        emit logMessage(QStringLiteral("[TCP] 客户端已连接: %1:%2")
                            .arg(client->peerAddress().toString())
                            .arg(client->peerPort()));
        emit statusChanged(true, listeningPort_, clients_.size(), lastError_);
    }
}

void TcpPointCloudServer::onClientDisconnected()
{
    auto *client = qobject_cast<QTcpSocket *>(sender());
    removeClient(client);
}



QByteArray TcpPointCloudServer::serializeFrame(const PointCloudFrame &frame) const
{
    QJsonObject root;
    root.insert(QStringLiteral("sequence"), QString::number(frame.sequence));
    root.insert(QStringLiteral("timestamp"), frame.timestamp.toString(Qt::ISODateWithMs));
    root.insert(QStringLiteral("chirpCount"), frame.chirpCount);
    root.insert(QStringLiteral("sampleCount"), frame.sampleCount);
    root.insert(QStringLiteral("pointcloud_num"), frame.points.size());

    QJsonArray points;
    for (const PointCloudPoint &point : frame.points) {
        QJsonObject item;
        item.insert(QStringLiteral("x"), round2(point.x));
        item.insert(QStringLiteral("y"), round2(point.y));
        item.insert(QStringLiteral("z"), round2(point.z));
        item.insert(QStringLiteral("v"), round2(point.velocity));
        item.insert(QStringLiteral("intensity_db"), round2(10*log10(point.intensity)));
        item.insert(QStringLiteral("rangeBin"), point.rangeBin);
        item.insert(QStringLiteral("dopplerBin"), point.dopplerBin);
        points.push_back(item);
    }
    root.insert(QStringLiteral("points"), points);

    QByteArray payload = QJsonDocument(root).toJson(QJsonDocument::Compact);
    payload.append('\n');
    return payload;
}

void TcpPointCloudServer::removeClient(QTcpSocket *client)
{
    if (!client) {
        return;
    }

    const int removed = clients_.removeAll(client);
    if (removed > 0) {
        emit logMessage(QStringLiteral("[TCP] 客户端断开: %1:%2")
                            .arg(client->peerAddress().toString())
                            .arg(client->peerPort()));
        emit statusChanged(server_->isListening(), listeningPort_, clients_.size(), lastError_);
    }

    client->disconnect(this);
    client->deleteLater();
}
