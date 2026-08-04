import QtQuick 2.15
import QtQuick.Controls 2.15
import QtQuick.Layouts 1.15
import Robot.Arm 1.0

Item {
    id: settingsPage
    Component.onCompleted: {
        tfIP.text = Backend.targetIP;
        tfSendPort.text = Backend.sendPort.toString();
        tfRecvPort.text = Backend.receivePort.toString();
    }
    ColumnLayout {
        anchors.centerIn: parent; spacing: 20
        Text { text: "设置"; font.pixelSize: 24; color: "#cdd6f4"; Layout.alignment: Qt.AlignHCenter }
        GridLayout {
            columns: 2; rowSpacing: 10; columnSpacing: 10
            Text { text: "目标 IP:"; color: "#cdd6f4" }
            TextField { id: tfIP; color: "#1e1e2e" }
            Text { text: "发送端口:"; color: "#cdd6f4" }
            TextField { id: tfSendPort; color: "#1e1e2e"; inputMethodHints: Qt.ImhDigitsOnly }
            Text { text: "接收端口:"; color: "#cdd6f4" }
            TextField { id: tfRecvPort; color: "#1e1e2e"; inputMethodHints: Qt.ImhDigitsOnly }
        }
        RowLayout {
            Layout.alignment: Qt.AlignHCenter; spacing: 20
            Button {
                text: "应用"; palette.buttonText: "white"; background: Rectangle { color: "#a6e3a1" }
                onClicked: {
                    Backend.targetIP = tfIP.text;
                    Backend.sendPort = parseInt(tfSendPort.text);
                    Backend.receivePort = parseInt(tfRecvPort.text);
                    stackView.pop();
                }
            }
            Button { text: "返回"; onClicked: stackView.pop() }
        }
    }
}