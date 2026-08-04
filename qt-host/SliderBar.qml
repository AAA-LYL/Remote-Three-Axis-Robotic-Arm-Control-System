import QtQuick 2.15
import QtQuick.Controls 2.15

Item {
    id: barItem
    property string label: ""
    property real value: 0
    property real min: -180
    property real max: 180
    implicitHeight: 22

    Row {
        anchors.fill: parent; spacing: 4
        Text { width: 80; text: label; color: "#cdd6f4"; font.pixelSize: 11; verticalAlignment: Text.AlignVCenter }
        ProgressBar {
            id: progress
            width: parent.width - 80 - 50; height: parent.height - 4; anchors.verticalCenter: parent.verticalCenter
            from: barItem.min; to: barItem.max; value: barItem.value
            background: Rectangle { color: "#45475a"; radius: 3 }
            contentItem: Item {
                Rectangle {
                    width: progress.width * (progress.value - progress.from) / (progress.to - progress.from)
                    height: parent.height; radius: 3; color: "#89b4fa"
                }
            }
        }
        Text { width: 45; text: barItem.value.toFixed(1); color: "#cdd6f4"; font.pixelSize: 11; verticalAlignment: Text.AlignVCenter }
    }
}