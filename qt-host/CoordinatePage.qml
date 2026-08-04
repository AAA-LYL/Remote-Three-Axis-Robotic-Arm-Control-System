import QtQuick 2.15
import QtQuick.Controls 2.15
import QtQuick.Layouts 1.15
import Robot.Arm 1.0

Item {
    id: coordinatePage

    RowLayout {
        anchors.fill: parent
        anchors.margins: 10
        spacing: 15

        // ========== 左侧：输入区 ==========
        ColumnLayout {
            Layout.preferredWidth: 250
            Layout.fillHeight: true
            spacing: 10
            Text { text: "三维坐标移动"; font.pixelSize: 20; color: "#cdd6f4" }
            GridLayout {
                columns: 2; rowSpacing: 8; columnSpacing: 5
                Text { text: "X:"; color: "#cdd6f4" }
                TextField { id: tfX; text: Backend.cachedX.toFixed(2); color: "#1e1e2e" }
                Text { text: "Y:"; color: "#cdd6f4" }
                TextField { id: tfY; text: Backend.cachedY.toFixed(2); color: "#1e1e2e" }
                Text { text: "Z:"; color: "#cdd6f4" }
                TextField { id: tfZ; text: Backend.cachedZ.toFixed(2); color: "#1e1e2e" }
                Text { text: "姿态角 att:"; color: "#cdd6f4" }
                TextField { id: tfAtt; text: Backend.cachedAtt.toFixed(2); color: "#1e1e2e" }
                Text { text: "抓手旋转 a5:"; color: "#cdd6f4" }
                TextField { id: tfA5; text: Backend.cachedA5.toFixed(2); color: "#1e1e2e" }
                Text { text: "抓手抓握 a6:"; color: "#cdd6f4" }
                TextField { id: tfA6; text: Backend.cachedA6.toFixed(2); color: "#1e1e2e" }
                Text { text: "时间(ms):"; color: "#cdd6f4" }
                TextField { id: tfTime; text: "2000"; color: "#1e1e2e" }
            }
            Button {
                text: "发送"
                background: Rectangle { color: "#a6e3a1" }
                onClicked: Backend.sendCoordinate(
                    parseFloat(tfX.text), parseFloat(tfY.text),
                    parseFloat(tfZ.text), parseFloat(tfAtt.text),
                    parseFloat(tfA5.text), parseFloat(tfA6.text),
                    parseInt(tfTime.text))
            }
            Button { text: "返回主界面"; onClicked: stackView.pop() }
        }

        // ========== 右侧：模拟图 + 数据 ==========
        ColumnLayout {
            Layout.fillWidth: true
            Layout.fillHeight: true
            spacing: 8

            // 机械臂模拟图（大小与主界面一致）
            ArmCanvas {
                Layout.fillWidth: true
                Layout.preferredHeight: 350
            }

            // 下部：数据区域（水平三列）
            RowLayout {
                Layout.fillWidth: true
                Layout.fillHeight: true      // 占据剩余空间
                spacing: 12

                // 角度进度条
                ColumnLayout {
                    Layout.fillWidth: true
                    spacing: 2
                    Repeater {
                        model: [
                            { name: "底座(t1)", prop: "t1", min: -135, max: 135 },
                            { name: "肩(t2)", prop: "t2", min: -90, max: 90 },
                            { name: "肘(t3)", prop: "t3", min: -133.5, max: 136.5 },
                            { name: "腕(t4)", prop: "t4", min: -90, max: 180 },
                            { name: "抓手旋转(a5)", prop: "a5", min: -90, max: 90 },
                            { name: "抓手闭合(a6)", prop: "a6", min: 0, max: 90 }
                        ]
                        delegate: SliderBar {
                            Layout.fillWidth: true
                            Layout.preferredHeight: 20
                            label: modelData.name
                            value: Backend[modelData.prop]
                            min: modelData.min
                            max: modelData.max
                        }
                    }
                }

                // 实际末端坐标
                ColumnLayout {
                    Layout.preferredWidth: 140
                    spacing: 2
                    Text { text: "实际末端坐标"; color: "#cdd6f4"; font.pixelSize: 12; font.bold: true }
                    Text { text: "X = " + Backend.effectorX.toFixed(1); color: "#a6adc8"; font.pixelSize: 12 }
                    Text { text: "Y = " + Backend.effectorY.toFixed(1); color: "#a6adc8"; font.pixelSize: 12 }
                    Text { text: "Z = " + Backend.effectorZ.toFixed(1); color: "#a6adc8"; font.pixelSize: 12 }
                    Text { text: "R = " + Backend.radialR.toFixed(1); color: "#a6adc8"; font.pixelSize: 12 }
                    Text { text: "Att = " + Backend.attAngle.toFixed(1) + "°"; color: "#a6adc8"; font.pixelSize: 12 }
                }

                // 预计末端坐标
                ColumnLayout {
                    Layout.preferredWidth: 140
                    spacing: 2
                    Text { text: "预计末端坐标"; color: "#f9e2af"; font.pixelSize: 12; font.bold: true }
                    Text { text: "X = " + Backend.virtualX.toFixed(1); color: "#a6adc8"; font.pixelSize: 12 }
                    Text { text: "Y = " + Backend.virtualY.toFixed(1); color: "#a6adc8"; font.pixelSize: 12 }
                    Text { text: "Z = " + Backend.virtualZ.toFixed(1); color: "#a6adc8"; font.pixelSize: 12 }
                    Text { text: "R = " + Backend.virtualR.toFixed(1); color: "#a6adc8"; font.pixelSize: 12 }
                    Text { text: "Att = " + Backend.virtualAtt.toFixed(1) + "°"; color: "#a6adc8"; font.pixelSize: 12 }
                }
            }
        }
    }
}