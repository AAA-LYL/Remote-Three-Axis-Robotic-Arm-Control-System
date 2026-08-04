import QtQuick
import QtQuick.Controls
import QtQuick.Layouts

Item {
    id: root
    property var angles: [0.0,0.0,0.0,0.0,0.0,0.0]

    ColumnLayout {
        anchors.fill: parent
        spacing: 4
        Label {
            text: "舵机角度"
            font.pixelSize: 16
            color: "#ccc"
            Layout.alignment: Qt.AlignHCenter
        }

        Repeater {
            model: ["t1","t2","t3","t4","a5","a6"]
            RowLayout {
                Layout.fillWidth: true
                spacing: 6
                Label {
                    text: modelData + ":"
                    Layout.preferredWidth: 25
                    color: "#aaa"; font.pixelSize: 11
                }
                Rectangle {
                    Layout.fillWidth: true
                    height: 8
                    radius: 4
                    color: "#2a2a3a"
                    Rectangle {
                        height: parent.height
                        radius: 4
                        color: "#6c8cff"
                        width: {
                            let ranges = [[-135,135],[-90,90],[-133.5,136.5],[-90,180],[-90,90],[0,90]]
                            let min = ranges[index][0], max = ranges[index][1]
                            let angle = root.angles[index]
                            let ratio = (angle - min) / (max - min)
                            return parent.width * Math.max(0, Math.min(1, ratio))
                        }
                    }
                }
                Label {
                    text: root.angles[index].toFixed(1) + "°"
                    Layout.preferredWidth: 45
                    color: "#ddd"; font.pixelSize: 10
                }
            }
        }
    }
}