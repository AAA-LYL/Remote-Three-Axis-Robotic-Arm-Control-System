#ifndef BACKEND_H
#define BACKEND_H

#include <QObject>
#include <QtMath>
#include "udp.h"

class Backend : public QObject
{
    Q_OBJECT

    // 配置属性
    Q_PROPERTY(QString targetIP READ targetIP WRITE setTargetIP NOTIFY targetIPChanged)
    Q_PROPERTY(int sendPort READ sendPort WRITE setSendPort NOTIFY sendPortChanged)
    Q_PROPERTY(int receivePort READ receivePort WRITE setReceivePort NOTIFY receivePortChanged)

    // 实际关节角度（来自 S 指令）
    Q_PROPERTY(qreal t1 READ t1 NOTIFY anglesChanged)
    Q_PROPERTY(qreal t2 READ t2 NOTIFY anglesChanged)
    Q_PROPERTY(qreal t3 READ t3 NOTIFY anglesChanged)
    Q_PROPERTY(qreal t4 READ t4 NOTIFY anglesChanged)
    Q_PROPERTY(qreal a5 READ a5 NOTIFY anglesChanged)
    Q_PROPERTY(qreal a6 READ a6 NOTIFY anglesChanged)

    // 摇杆/滑条控制值
    Q_PROPERTY(int joystickLX READ joystickLX WRITE setJoystickLX)
    Q_PROPERTY(int joystickLY READ joystickLY WRITE setJoystickLY)
    Q_PROPERTY(int joystickRX READ joystickRX WRITE setJoystickRX)
    Q_PROPERTY(int joystickRY READ joystickRY WRITE setJoystickRY)
    Q_PROPERTY(qreal slider1 READ slider1 WRITE setSlider1 NOTIFY slider1Changed)
    Q_PROPERTY(qreal slider2 READ slider2 WRITE setSlider2 NOTIFY slider2Changed)

    // 摇杆发送使能标志（QML 可读可写）
    Q_PROPERTY(bool joystickActive READ joystickActive WRITE setJoystickActive NOTIFY joystickActiveChanged)

    // 实际末端信息（正解结果）
    Q_PROPERTY(qreal effectorX READ effectorX NOTIFY effectorChanged)
    Q_PROPERTY(qreal effectorY READ effectorY NOTIFY effectorChanged)
    Q_PROPERTY(qreal effectorZ READ effectorZ NOTIFY effectorChanged)
    Q_PROPERTY(qreal radialR READ radialR NOTIFY effectorChanged)
    Q_PROPERTY(qreal attAngle READ attAngle NOTIFY effectorChanged)

    // 虚拟/预计末端信息（来自 VS 指令）
    Q_PROPERTY(qreal virtualX READ virtualX NOTIFY virtualChanged)
    Q_PROPERTY(qreal virtualY READ virtualY NOTIFY virtualChanged)
    Q_PROPERTY(qreal virtualZ READ virtualZ NOTIFY virtualChanged)
    Q_PROPERTY(qreal virtualR READ virtualR NOTIFY virtualChanged)
    Q_PROPERTY(qreal virtualAtt READ virtualAtt NOTIFY virtualChanged)

    // 三维坐标缓存
    Q_PROPERTY(qreal cachedX READ cachedX NOTIFY cachedCoordChanged)
    Q_PROPERTY(qreal cachedY READ cachedY NOTIFY cachedCoordChanged)
    Q_PROPERTY(qreal cachedZ READ cachedZ NOTIFY cachedCoordChanged)
    Q_PROPERTY(qreal cachedAtt READ cachedAtt NOTIFY cachedCoordChanged)
    Q_PROPERTY(qreal cachedA5 READ cachedA5 NOTIFY cachedCoordChanged)
    Q_PROPERTY(qreal cachedA6 READ cachedA6 NOTIFY cachedCoordChanged)

public:
    explicit Backend(QObject *parent = nullptr);

    QString targetIP() const;
    void setTargetIP(const QString &ip);
    int sendPort() const;
    void setSendPort(int port);
    int receivePort() const;
    void setReceivePort(int port);

    qreal t1() const; qreal t2() const; qreal t3() const; qreal t4() const;
    qreal a5() const; qreal a6() const;

    int joystickLX() const; void setJoystickLX(int val);
    int joystickLY() const; void setJoystickLY(int val);
    int joystickRX() const; void setJoystickRX(int val);
    int joystickRY() const; void setJoystickRY(int val);
    qreal slider1() const; void setSlider1(qreal val);
    qreal slider2() const; void setSlider2(qreal val);

    bool joystickActive() const;
    void setJoystickActive(bool active);
    Q_INVOKABLE void resumeJoystick();   // 可由 QML 调用恢复摇杆
    Q_INVOKABLE void switchMode(int mode);
    qreal effectorX() const; qreal effectorY() const; qreal effectorZ() const;
    qreal radialR() const; qreal attAngle() const;

    qreal virtualX() const; qreal virtualY() const; qreal virtualZ() const;
    qreal virtualR() const; qreal virtualAtt() const;

    qreal cachedX() const; qreal cachedY() const; qreal cachedZ() const;
    qreal cachedAtt() const; qreal cachedA5() const; qreal cachedA6() const;

public slots:
    void updateJoystick();
    void sendStop();
    void sendCoordinate(qreal x, qreal y, qreal z, qreal att, qreal a5, qreal a6, int timeMs);
    void onDataReceived(const QString &data, const QString &ip, int port);

signals:
    void targetIPChanged();
    void sendPortChanged();
    void receivePortChanged();
    void anglesChanged();
    void effectorChanged();
    void slider1Changed();
    void slider2Changed();
    void joystickActiveChanged();
    void virtualChanged();
    void cachedCoordChanged();

private:
    void parseStatusMessage(const QString &msg);
    void parseVirtualMessage(const QString &msg);
    void calculateForwardKinematics();
    void calculateVirtualKinematics(qreal t1, qreal t2, qreal t3, qreal t4);

    udp m_udp;

    QString m_targetIP {"192.168.124.88"};
    int m_sendPort {10086};
    int m_receivePort {12345};

    qreal m_t1{0}, m_t2{0}, m_t3{0}, m_t4{0}, m_a5{0}, m_a6{0};
    int m_joystickLX{0}, m_joystickLY{0}, m_joystickRX{0}, m_joystickRY{0};
    qreal m_slider1{0}, m_slider2{0};
    bool m_joystickActive {true};

    qreal m_effectorX{0}, m_effectorY{0}, m_effectorZ{0}, m_radialR{0}, m_attAngle{0};
    qreal m_virtualX{0}, m_virtualY{0}, m_virtualZ{0}, m_virtualR{0}, m_virtualAtt{0};
    qreal m_cachedX{0}, m_cachedY{0}, m_cachedZ{0}, m_cachedAtt{0}, m_cachedA5{0}, m_cachedA6{0};
};

#endif // BACKEND_H
