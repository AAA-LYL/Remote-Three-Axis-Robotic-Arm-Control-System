import QtQuick
import QtQuick.Controls
import QtQuick.Layouts

Page {
    id: page
    property var angles: [0.0,0.0,0.0,0.0,0.0,0.0]
    property string targetIp
    property int targetPort

    background: Rectangle { color: "#12121c" }

    Timer {
        id: sendTimer
        interval: 50; repeat: true; running: true
        onTriggered: {
            let lx = joyLeft.lx, ly = joyLeft.ly
            let rx = joyRight.lx, ry = joyRight.ly
            let s1 = sliderGripper.value, s2 = sliderAttitude.value
            let msg = `J,${lx},${ly},${rx},${ry},${s1},${s2}`
            myUdp.send(msg, targetIp, targetPort)
        }
    }

    RowLayout {
        anchors.fill: parent
        anchors.margins: 15
        spacing: 15

        // 左侧控制区
        ColumnLayout {
            Layout.fillHeight: true
            Layout.preferredWidth: parent.width * 0.6
            spacing: 15

            // 双摇杆
            RowLayout {
                Layout.fillWidth: true
                Layout.fillHeight: true
                spacing: 30
                Item {
                    Layout.preferredWidth: 130
                    Layout.preferredHeight: 130
                    Layout.alignment: Qt.AlignCenter
                    Joystick {
                        id: joyLeft
                        anchors.centerIn: parent
                        label: "底座/径向"
                    }
                }
                Item {
                    Layout.preferredWidth: 130
                    Layout.preferredHeight: 130
                    Layout.alignment: Qt.AlignCenter
                    Joystick {
                        id: joyRight
                        anchors.centerIn: parent
                        label: "夹爪/高度"
                    }
                }
            }

            // 滑条（限制宽度）
            RowLayout {
                Layout.fillWidth: true
                spacing: 20
                ColumnLayout {
                    Layout.fillWidth: true
                    Layout.maximumWidth: 250
                    Label {
                        text: "抓手旋转: " + sliderGripper.value.toFixed(0) + "°"
                        color: "#aaa"; font.pixelSize: 12
                    }
                    Slider {
                        id: sliderGripper
                        from: -90; to: 90; value: 0
                        Layout.fillWidth: true
                    }
                }
                ColumnLayout {
                    Layout.fillWidth: true
                    Layout.maximumWidth: 250
                    Label {
                        text: "末端姿态: " + sliderAttitude.value.toFixed(0) + "°"
                        color: "#aaa"; font.pixelSize: 12
                    }
                    Slider {
                        id: sliderAttitude
                        from: -90; to: 180; value: 0
                        Layout.fillWidth: true
                    }
                }
            }

            // 急停
            Button {
                text: "急停"
                Layout.alignment: Qt.AlignHCenter
                font.pixelSize: 14
                palette.buttonText: "#fff"
                background: Rectangle {
                    radius: 8
                    color: parent.down ? "#cc3333" : "#e63946"
                }
                onClicked: myUdp.send("STOP", targetIp, targetPort)
            }
        }

        // 右侧状态面板（角度 + 图形模拟）
        Item {
            Layout.fillHeight: true
            Layout.fillWidth: true
            ColumnLayout {
                anchors.fill: parent
                spacing: 10
                AngleDisplay {
                    Layout.fillWidth: true
                    Layout.preferredHeight: parent.height * 0.5
                    angles: page.angles
                }
                ArmSimulation {
                    Layout.fillWidth: true
                    Layout.fillHeight: true
                    angles: page.angles
                }
            }
        }
    }
}