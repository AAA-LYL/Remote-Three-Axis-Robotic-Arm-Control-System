#include "backend.h"
#include <QDebug>
#include <QtMath>

Backend::Backend(QObject *parent) : QObject(parent)
{
    connect(&m_udp, &udp::dataReceived, this, &Backend::onDataReceived);
    m_udp.bind(m_receivePort);
}

// ---------- 配置属性 ----------
QString Backend::targetIP() const { return m_targetIP; }
void Backend::setTargetIP(const QString &ip) {
    if (ip != m_targetIP) { m_targetIP = ip; emit targetIPChanged(); }
}
int Backend::sendPort() const { return m_sendPort; }
void Backend::setSendPort(int port) {
    if (port != m_sendPort) { m_sendPort = port; emit sendPortChanged(); }
}
int Backend::receivePort() const { return m_receivePort; }
void Backend::setReceivePort(int port) {
    if (port != m_receivePort) {
        m_receivePort = port;
        m_udp.bind(m_receivePort);
        emit receivePortChanged();
    }
}

// ---------- 关节角度 ----------
qreal Backend::t1() const { return m_t1; }
qreal Backend::t2() const { return m_t2; }
qreal Backend::t3() const { return m_t3; }
qreal Backend::t4() const { return m_t4; }
qreal Backend::a5() const { return m_a5; }
qreal Backend::a6() const { return m_a6; }

// ---------- 摇杆/滑条 ----------
int Backend::joystickLX() const { return m_joystickLX; }
void Backend::setJoystickLX(int val) { m_joystickLX = val; resumeJoystick(); }
int Backend::joystickLY() const { return m_joystickLY; }
void Backend::setJoystickLY(int val) { m_joystickLY = val; resumeJoystick(); }
int Backend::joystickRX() const { return m_joystickRX; }
void Backend::setJoystickRX(int val) { m_joystickRX = val; resumeJoystick(); }
int Backend::joystickRY() const { return m_joystickRY; }
void Backend::setJoystickRY(int val) { m_joystickRY = val; resumeJoystick(); }

qreal Backend::slider1() const { return m_slider1; }
void Backend::setSlider1(qreal val) {
    if (val != m_slider1) { m_slider1 = val; emit slider1Changed(); }
    resumeJoystick();
}
qreal Backend::slider2() const { return m_slider2; }
void Backend::setSlider2(qreal val) {
    if (val != m_slider2) { m_slider2 = val; emit slider2Changed(); }
    resumeJoystick();
}

bool Backend::joystickActive() const { return m_joystickActive; }
void Backend::setJoystickActive(bool active) {
    if (active != m_joystickActive) {
        m_joystickActive = active;
        emit joystickActiveChanged();
    }
}
void Backend::resumeJoystick() { setJoystickActive(true); }

// ---------- 实际末端信息 ----------
qreal Backend::effectorX() const { return m_effectorX; }
qreal Backend::effectorY() const { return m_effectorY; }
qreal Backend::effectorZ() const { return m_effectorZ; }
qreal Backend::radialR() const { return m_radialR; }
qreal Backend::attAngle() const { return m_attAngle; }

// ---------- 虚拟末端信息 ----------
qreal Backend::virtualX() const { return m_virtualX; }
qreal Backend::virtualY() const { return m_virtualY; }
qreal Backend::virtualZ() const { return m_virtualZ; }
qreal Backend::virtualR() const { return m_virtualR; }
qreal Backend::virtualAtt() const { return m_virtualAtt; }

// ---------- 三维缓存 ----------
qreal Backend::cachedX() const { return m_cachedX; }
qreal Backend::cachedY() const { return m_cachedY; }
qreal Backend::cachedZ() const { return m_cachedZ; }
qreal Backend::cachedAtt() const { return m_cachedAtt; }
qreal Backend::cachedA5() const { return m_cachedA5; }
qreal Backend::cachedA6() const { return m_cachedA6; }

// ---------- 指令发送 ----------
void Backend::updateJoystick() {
    if (!m_joystickActive)
        return;

    QString cmd = QString("J,%1,%2,%3,%4,%5,%6")
                      .arg(m_joystickLX)
                      .arg(m_joystickLY)
                      .arg(m_joystickRX)
                      .arg(m_joystickRY)
                      .arg(m_slider1, 0, 'f', 1)
                      .arg(m_slider2, 0, 'f', 1);
    m_udp.send(cmd.toUtf8(), m_targetIP, m_sendPort);
}

void Backend::sendStop() {
    m_udp.send(QByteArray("STOP"), m_targetIP, m_sendPort);
}

void Backend::switchMode(int mode) {
    QString cmd = QString("MODE,%1").arg(mode);
    m_udp.send(cmd.toUtf8(), m_targetIP, m_sendPort);
}

void Backend::sendCoordinate(qreal x, qreal y, qreal z, qreal att, qreal a5, qreal a6, int timeMs) {
    // 暂停摇杆发送，防止覆盖坐标移动指令
    setJoystickActive(false);

    QString cmd = QString("M,%1,%2,%3,%4,%5,%6,%7")
                      .arg(x, 0, 'f', 2).arg(y, 0, 'f', 2).arg(z, 0, 'f', 2)
                      .arg(att, 0, 'f', 2).arg(a5, 0, 'f', 2).arg(a6, 0, 'f', 2).arg(timeMs);
    m_udp.send(cmd.toUtf8(), m_targetIP, m_sendPort);
    m_cachedX = x; m_cachedY = y; m_cachedZ = z;
    m_cachedAtt = att; m_cachedA5 = a5; m_cachedA6 = a6;
    emit cachedCoordChanged();
}

// ---------- 数据接收与处理 ----------
void Backend::onDataReceived(const QString &data, const QString &ip, int port) {
    Q_UNUSED(ip); Q_UNUSED(port);
    if (data.startsWith("S,")) {
        parseStatusMessage(data);
    } else if (data.startsWith("VS,")) {
        parseVirtualMessage(data);
    }
}

void Backend::parseStatusMessage(const QString &msg) {
    QStringList parts = msg.split(',');
    if (parts.size() < 7) return;
    bool ok;
    qreal t1 = parts[1].toDouble(&ok); if (!ok) return;
    qreal t2 = parts[2].toDouble(&ok); if (!ok) return;
    qreal t3 = parts[3].toDouble(&ok); if (!ok) return;
    qreal t4 = parts[4].toDouble(&ok); if (!ok) return;
    qreal a5 = parts[5].toDouble(&ok); if (!ok) return;
    qreal a6 = parts[6].toDouble(&ok); if (!ok) return;

    if (m_t1==t1 && m_t2==t2 && m_t3==t3 && m_t4==t4 && m_a5==a5 && m_a6==a6) return;
    m_t1=t1; m_t2=t2; m_t3=t3; m_t4=t4; m_a5=a5; m_a6=a6;
    emit anglesChanged();
    calculateForwardKinematics();
}

void Backend::parseVirtualMessage(const QString &msg) {
    QStringList parts = msg.split(',');
    if (parts.size() < 7) return;
    bool ok;
    qreal t1 = parts[1].toDouble(&ok); if (!ok) return;
    qreal t2 = parts[2].toDouble(&ok); if (!ok) return;
    qreal t3 = parts[3].toDouble(&ok); if (!ok) return;
    qreal t4 = parts[4].toDouble(&ok); if (!ok) return;
    calculateVirtualKinematics(t1, t2, t3, t4);
}

void Backend::calculateForwardKinematics() {
    // 竖直基准：t2=0 时大臂竖直向上，水平距离用 sin，垂直高度用 cos
    const double h = 7.0;
    const double L1 = 10.5;
    const double L2 = 9.5;
    const double L3 = 16.0;

    double rad1 = qDegreesToRadians(m_t1);
    double ang1 = m_t2;
    double ang2 = m_t2 + m_t3;
    double ang3 = m_t2 + m_t3 + m_t4;

    double R1 = L1 * sin(qDegreesToRadians(ang1));
    double Z1 = h + L1 * cos(qDegreesToRadians(ang1));
    double R2 = R1 + L2 * sin(qDegreesToRadians(ang2));
    double Z2 = Z1 + L2 * cos(qDegreesToRadians(ang2));
    double Rtip = R2 + L3 * sin(qDegreesToRadians(ang3));
    double Ztip = Z2 + L3 * cos(qDegreesToRadians(ang3));

    m_effectorX = Rtip * cos(rad1);
    m_effectorY = Rtip * sin(rad1);
    m_effectorZ = Ztip;
    m_radialR = Rtip;
    m_attAngle = ang3;
    emit effectorChanged();

    m_cachedX = m_effectorX; m_cachedY = m_effectorY; m_cachedZ = m_effectorZ;
    m_cachedAtt = m_attAngle; m_cachedA5 = m_a5; m_cachedA6 = m_a6;
    emit cachedCoordChanged();
}

void Backend::calculateVirtualKinematics(qreal t1, qreal t2, qreal t3, qreal t4) {
    const double h = 7.0;
    const double L1 = 10.5;
    const double L2 = 9.5;
    const double L3 = 16.0;

    double rad1 = qDegreesToRadians(t1);
    double ang1 = t2, ang2 = t2+t3, ang3 = t2+t3+t4;

    double R1 = L1 * sin(qDegreesToRadians(ang1));
    double Z1 = h + L1 * cos(qDegreesToRadians(ang1));
    double R2 = R1 + L2 * sin(qDegreesToRadians(ang2));
    double Z2 = Z1 + L2 * cos(qDegreesToRadians(ang2));
    double Rtip = R2 + L3 * sin(qDegreesToRadians(ang3));
    double Ztip = Z2 + L3 * cos(qDegreesToRadians(ang3));

    m_virtualX = Rtip * cos(rad1);
    m_virtualY = Rtip * sin(rad1);
    m_virtualZ = Ztip;
    m_virtualR = Rtip;
    m_virtualAtt = ang3;
    emit virtualChanged();
}