#include "udp.h"
#include <QDebug>

udp::udp(QObject *parent) : QObject{parent}
{
    Socket = new QUdpSocket(this);
    connect(Socket, &QUdpSocket::readyRead, this, &udp::receive);
}

void udp::bind(quint16 port)
{
    if (Socket->state() == QAbstractSocket::BoundState) {
        Socket->close();
    }

    if (!Socket->bind(QHostAddress::AnyIPv4, port)) {
        qDebug() << "UDP bind failed on port" << port << ":" << Socket->errorString();
    } else {
        qDebug() << "UDP bound on port" << port;
    }
}

void udp::send(const QByteArray &str, const QString &ip, quint16 port)
{
    int sent = Socket->writeDatagram(str, QHostAddress(ip), port);
    if (sent <= 0) {
        qDebug() << "UDP send failed:" << Socket->errorString();
    }
}

void udp::receive()
{
    while (Socket->hasPendingDatagrams()) {
        QByteArray buffer;
        buffer.resize(Socket->pendingDatagramSize());

        QHostAddress sender;
        quint16 senderPort = 0;
        Socket->readDatagram(buffer.data(), buffer.size(), &sender, &senderPort);

        QString data = QString::fromUtf8(buffer);
        if (data.isEmpty() || sender.isNull()) {
            continue;
        }

        qDebug() << "Received UDP message from" << sender.toString() << ":" << senderPort << data;
        emit dataReceived(data, sender.toString(), senderPort);
    }
}
