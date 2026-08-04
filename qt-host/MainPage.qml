import QtQuick 2.15
import QtQuick.Controls 2.15
import QtQuick.Layouts 1.15
import Robot.Arm 1.0

Item {
    id: mainPage

    // 人脸跟踪状态
    property bool faceTracking: false

    Timer {
        interval: 50; running: true; repeat: true
        onTriggered: Backend.updateJoystick()
    }

    RowLayout {
        anchors.fill: parent
        anchors.margins: 10
        spacing: 15

        // ========== 左侧区域 ==========
        ColumnLayout {
            Layout.alignment: Qt.AlignVCenter
            spacing: 6
            Layout.preferredWidth: 160

            // 滑块和摇杆在人脸跟踪时隐藏
            Text { text: "抓手旋转角度"; color: "#a6adc8"; font.pixelSize: 11; Layout.alignment: Qt.AlignHCenter; visible: !faceTracking }
            Text { text: "S1: " + Backend.slider1.toFixed(1) + "°"; color: "#cdd6f4"; font.pixelSize: 13; Layout.alignment: Qt.AlignHCenter; visible: !faceTracking }
            Slider {
                id: s1Slider
                Layout.preferredHeight: 180; Layout.preferredWidth: 40; Layout.alignment: Qt.AlignHCenter
                orientation: Qt.Vertical; from: -90; to: 90
                value: Backend.slider1
                onValueChanged: Backend.slider1 = value
                transform: Rotation { origin.x: s1Slider.width/2; origin.y: s1Slider.height/2; angle: -45 }
                visible: !faceTracking
            }

            VirtualJoystick {
                id: leftJoystick
                Layout.preferredWidth: 180
                Layout.preferredHeight: 180
                Layout.alignment: Qt.AlignHCenter
                onJoystickValueChanged: function(x, y) { Backend.joystickLX = x; Backend.joystickLY = y }
                directionLock: true
                visible: !faceTracking
            }

            Text { text: "LX: 底座旋转\nLY: 径向距离"; color: "#a6adc8"; font.pixelSize: 11; horizontalAlignment: Text.AlignHCenter; Layout.alignment: Qt.AlignHCenter; visible: !faceTracking }
        }

        // ========== 中间区域 ==========
        ColumnLayout {
            Layout.fillWidth: true; Layout.fillHeight: true; spacing: 10

            // 机械臂图始终显示
            Canvas {
                id: armCanvas
                Layout.fillWidth: true; Layout.preferredHeight: 350
                onPaint: {
                    var ctx = getContext("2d");
                    ctx.clearRect(0, 0, width, height);
                    var h = 7, L1 = 10.5, L3 = 9.5, L4 = 15;
                    var t2 = Backend.t2, t3 = Backend.t3, t4 = Backend.t4;
                    function rad(deg) { return deg * Math.PI / 180; }
                    var angle1 = t2;
                    var angle2 = t2 + t3;
                    var angle3 = t2 + t3 + t4;
                    var shoulderX = 0, shoulderY = h;
                    var elbowX = L1 * Math.sin(rad(angle1));
                    var elbowY = h + L1 * Math.cos(rad(angle1));
                    var wristX = elbowX + L3 * Math.sin(rad(angle2));
                    var wristY = elbowY + L3 * Math.cos(rad(angle2));
                    var tipX = wristX + L4 * Math.sin(rad(angle3));
                    var tipY = wristY + L4 * Math.cos(rad(angle3));
                    var maxReach = L1 + L3 + L4 + 5;
                    var scale = Math.min((width-40) / (2*maxReach), (height-40) / (h + maxReach));
                    var offsetX = width/2, offsetY = height - 20;
                    function mapX(wx) { return offsetX + wx * scale; }
                    function mapY(wy) { return offsetY - wy * scale; }
                    ctx.fillStyle = "#585b70";
                    ctx.fillRect(mapX(-3), mapY(0), 6*scale, -h*scale);
                    ctx.strokeStyle = "#89b4fa"; ctx.lineWidth = 3;
                    ctx.beginPath();
                    ctx.moveTo(mapX(0), mapY(h));
                    ctx.lineTo(mapX(elbowX), mapY(elbowY));
                    ctx.lineTo(mapX(wristX), mapY(wristY));
                    ctx.lineTo(mapX(tipX), mapY(tipY));
                    ctx.stroke();
                    var joints = [{x:0, y:h}, {x:elbowX, y:elbowY}, {x:wristX, y:wristY}];
                    joints.forEach(function(j) {
                        ctx.beginPath(); ctx.arc(mapX(j.x), mapY(j.y), 4, 0, 2*Math.PI); ctx.fillStyle = "#f38ba8"; ctx.fill();
                    });
                    ctx.strokeStyle = "#f9e2af"; ctx.lineWidth = 2;
                    var tsx = mapX(tipX), tsy = mapY(tipY);
                    ctx.beginPath(); ctx.moveTo(tsx, tsy); ctx.lineTo(tsx - 8, tsy + 8);
                    ctx.moveTo(tsx, tsy); ctx.lineTo(tsx + 8, tsy + 8); ctx.stroke();
                }
                Connections { target: Backend; function onAnglesChanged() { armCanvas.requestPaint() } }
            }

            // 进度条区域始终显示
            RowLayout {
                Layout.fillWidth: true; spacing: 15
                ColumnLayout {
                    Layout.fillWidth: true; spacing: 4
                    Repeater {
                        model: [
                            { name: "底座(t1)", prop: "t1", min: -135, max: 135 },
                            { name: "肩(t2)",   prop: "t2", min: -90,  max: 90 },
                            { name: "肘(t3)",   prop: "t3", min: -133.5, max: 136.5 },
                            { name: "腕(t4)",   prop: "t4", min: -90,  max: 180 },
                            { name: "抓手旋转(a5)", prop: "a5", min: -90, max: 90 },
                            { name: "抓手闭合(a6)", prop: "a6", min: 0,   max: 90 }
                        ]
                        delegate: SliderBar {
                            Layout.fillWidth: true; Layout.preferredHeight: 22
                            label: modelData.name; value: Backend[modelData.prop]; min: modelData.min; max: modelData.max
                        }
                    }
                }
                // 实际末端坐标始终显示
                ColumnLayout {
                    Layout.preferredWidth: 180; spacing: 4
                    Text { text: "实际末端坐标"; color: "#cdd6f4"; font.pixelSize: 14; font.bold: true }
                    Text { text: "X = " + Backend.effectorX.toFixed(1); color: "#a6adc8"; font.pixelSize: 13 }
                    Text { text: "Y = " + Backend.effectorY.toFixed(1); color: "#a6adc8"; font.pixelSize: 13 }
                    Text { text: "Z = " + Backend.effectorZ.toFixed(1); color: "#a6adc8"; font.pixelSize: 13 }
                    Text { text: "R = " + Backend.radialR.toFixed(1); color: "#a6adc8"; font.pixelSize: 13 }
                    Text { text: "Att = " + Backend.attAngle.toFixed(1) + "°"; color: "#a6adc8"; font.pixelSize: 13 }
                }
                // 预计末端坐标始终显示
                ColumnLayout {
                    Layout.preferredWidth: 180; spacing: 4
                    Text { text: "预计末端坐标"; color: "#f9e2af"; font.pixelSize: 14; font.bold: true }
                    Text { text: "X = " + Backend.virtualX.toFixed(1); color: "#a6adc8"; font.pixelSize: 13 }
                    Text { text: "Y = " + Backend.virtualY.toFixed(1); color: "#a6adc8"; font.pixelSize: 13 }
                    Text { text: "Z = " + Backend.virtualZ.toFixed(1); color: "#a6adc8"; font.pixelSize: 13 }
                    Text { text: "R = " + Backend.virtualR.toFixed(1); color: "#a6adc8"; font.pixelSize: 13 }
                    Text { text: "Att = " + Backend.virtualAtt.toFixed(1) + "°"; color: "#a6adc8"; font.pixelSize: 13 }
                }
            }

            // 底部按钮行
            RowLayout {
                Layout.alignment: Qt.AlignHCenter; spacing: 30

                // 设置、三维坐标按钮：人脸跟踪时隐藏
                Button {
                    text: "设置"; palette.buttonText: "white"; background: Rectangle { color: "#585b70" }
                    visible: !faceTracking
                    onClicked: stackView.push(settingsPageComp)
                }
                Button {
                    text: "三维坐标"; palette.buttonText: "white"; background: Rectangle { color: "#585b70" }
                    visible: !faceTracking
                    onClicked: stackView.push(coordinatePageComp)
                }

                // 急停按钮始终显示
                Button {
                    text: "急停"; palette.buttonText: "white"; background: Rectangle { color: "#d20f39" }
                    onClicked: Backend.sendStop()
                }

                // 人脸跟踪 / 取消人脸跟踪 按钮
                Button {
                    text: faceTracking ? "取消人脸跟踪" : "人脸跟踪"
                    palette.buttonText: "white"
                    background: Rectangle { color: faceTracking ? "#fab387" : "#a6e3a1" }
                    onClicked: {
                        faceTracking = !faceTracking;
                        if (faceTracking) {
                            Backend.switchMode(2);   // 启动人脸跟踪
                        } else {
                            Backend.switchMode(0);   // 退出人脸跟踪
                        }
                    }
                }
            }
        }

        // ========== 右侧区域 ==========
        ColumnLayout {
            Layout.alignment: Qt.AlignVCenter; spacing: 6; Layout.preferredWidth: 160

            // 右侧操控控件在人脸跟踪时隐藏
            Text { text: "夹爪闭合"; color: "#a6adc8"; font.pixelSize: 11; Layout.alignment: Qt.AlignHCenter; visible: !faceTracking }
            Text { text: "S2: " + Backend.slider2.toFixed(1) + "°"; color: "#cdd6f4"; font.pixelSize: 13; Layout.alignment: Qt.AlignHCenter; visible: !faceTracking }
            Slider {
                id: s2Slider
                Layout.preferredHeight: 180; Layout.preferredWidth: 40; Layout.alignment: Qt.AlignHCenter
                orientation: Qt.Vertical; from: 0; to: 90
                value: Backend.slider2
                onValueChanged: Backend.slider2 = value
                transform: Rotation { origin.x: s2Slider.width/2; origin.y: s2Slider.height/2; angle: 45 }
                visible: !faceTracking
            }
            VirtualJoystick {
                id: rightJoystick
                Layout.preferredWidth: 180
                Layout.preferredHeight: 180
                Layout.alignment: Qt.AlignHCenter
                onJoystickValueChanged: function(x, y) { Backend.joystickRX = x; Backend.joystickRY = y }
                directionLock: true
                visible: !faceTracking
            }
            Text { text: "RX: 末端姿态\nRY: 末端高度"; color: "#a6adc8"; font.pixelSize: 11; horizontalAlignment: Text.AlignHCenter; Layout.alignment: Qt.AlignHCenter; visible: !faceTracking }
        }
    }
}