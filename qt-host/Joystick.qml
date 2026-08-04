import QtQuick
import QtQuick.Controls

Item {
    id: joystick
    property int lx: 0
    property int ly: 0
    property string label: ""
    property bool directionLock: true

    width: 130; height: 130

    Rectangle {
        anchors.centerIn: parent
        width: parent.width * 0.9
        height: width
        radius: width / 2
        color: "#1e1e2e"
        border.color: "#3a3a4a"
        border.width: 2

        // 十字引导线
        Rectangle {
            anchors.centerIn: parent
            width: 2
            height: parent.height * 0.7
            color: "#3a3a4a"
        }
        Rectangle {
            anchors.centerIn: parent
            width: parent.width * 0.7
            height: 2
            color: "#3a3a4a"
        }
    }

    Rectangle {
        id: handle
        width: 36; height: 36
        radius: 18
        color: "#6c8cff"
        border.color: "#9aaaff"
        border.width: 2

        x: (parent.width - width) / 2
        y: (parent.height - height) / 2

        Behavior on x { NumberAnimation { duration: 100 } }
        Behavior on y { NumberAnimation { duration: 100 } }
    }

    MouseArea {
        anchors.fill: parent
        onPositionChanged: {
            let cx = parent.width / 2, cy = parent.height / 2
            let dx = mouseX - cx, dy = mouseY - cy
            let maxR = (Math.min(parent.width, parent.height) / 2) - handle.width/2 - 2

            if (directionLock) {
                if (Math.abs(dx) > Math.abs(dy)) dy = 0
                else dx = 0
            }

            let dist = Math.sqrt(dx*dx + dy*dy)
            if (dist > maxR) {
                let angle = Math.atan2(dy, dx)
                dx = maxR * Math.cos(angle)
                dy = maxR * Math.sin(angle)
            }

            lx = Math.round(dx / maxR * 100)
            ly = Math.round(dy / maxR * 100)
            handle.x = cx - handle.width/2 + dx
            handle.y = cy - handle.height/2 + dy
        }
        onReleased: {
            handle.x = (parent.width - handle.width) / 2
            handle.y = (parent.height - handle.height) / 2
            lx = 0; ly = 0
        }
    }

    Label {
        text: label + " (" + lx + "," + ly + ")"
        anchors.bottom: parent.bottom
        anchors.horizontalCenter: parent.horizontalCenter
        color: "#cccccc"
        font.pixelSize: 10
    }
}