#ifndef UDP_H
#define UDP_H

#include <QObject>
#include <QUdpSocket>

class udp : public QObject
{
    Q_OBJECT
public:
    explicit udp(QObject *parent = nullptr);
    Q_INVOKABLE void send(const QByteArray &str, const QString &ip, quint16 port);
    void bind(quint16 port);

signals:
    void dataReceived(const QString &data, const QString &ip, int port);

private slots:
    void receive();

private:
    QUdpSocket *Socket;
};

#endif