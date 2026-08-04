import QtQuick 2.15

Item {
    id: joystick
    width: 180
    height: 180

    property bool directionLock: true
    property real deadZoneRatio: 0.3        // 死区比例（0.2 表示中心 20% 区域可自由变向）
    property string mainDirection: ""
    property int outputX: 0
    property int outputY: 0
    property real knobRadius: 20

    signal joystickValueChanged(int x, int y)

    // 底座圆
    Rectangle {
        anchors.fill: parent
        radius: width / 2
        color: "#313244"
        border.color: "#585b70"
        border.width: 2
    }

    // 旋钮
    Rectangle {
        id: knob
        width: 2 * joystick.knobRadius
        height: 2 * joystick.knobRadius
        radius: joystick.knobRadius
        color: "#89b4fa"
        x: parent.width / 2 - knobRadius
        y: parent.height / 2 - knobRadius

        Text {
            anchors.centerIn: parent
            color: "#1e1e2e"
            font.pixelSize: 26
            font.bold: true
            text: {
                if (!joystick.mainDirection) return "✚"
                return joystick.mainDirection === "horizontal" ? "↔" : "↕"
            }
        }

        // 仅释放时动画回弹
        Behavior on x {
            enabled: !touchArea.pressed
            SmoothedAnimation { velocity: 400 }
        }
        Behavior on y {
            enabled: !touchArea.pressed
            SmoothedAnimation { velocity: 400 }
        }
    }

    MultiPointTouchArea {
        id: touchArea
        anchors.fill: parent
        minimumTouchPoints: 1
        maximumTouchPoints: 1

        property bool pressed: false

        touchPoints: [
            TouchPoint { id: point1 }
        ]

        onPressed: {
            pressed = true;
            mainDirection = "";
            updateKnobPosition(point1.x, point1.y);
        }
        onUpdated: {
            updateKnobPosition(point1.x, point1.y);
        }
        onReleased: {
            pressed = false;
            // 回中
            knob.x = joystick.width / 2 - knobRadius;
            knob.y = joystick.height / 2 - knobRadius;
            outputX = 0;
            outputY = 0;
            joystick.joystickValueChanged(0, 0);
            mainDirection = "";
        }
    }

    function updateKnobPosition(mx, my) {
        var centerX = joystick.width / 2;
        var centerY = joystick.height / 2;
        var dx = mx - centerX;
        var dy = my - centerY;
        var dist = Math.sqrt(dx * dx + dy * dy);
        var maxDist = joystick.width / 2 - knobRadius;   // 90-45=45

        // 限制在圆形范围内
        if (dist > maxDist) {
            var angle = Math.atan2(dy, dx);
            dx = maxDist * Math.cos(angle);
            dy = maxDist * Math.sin(angle);
            dist = maxDist;
        }

        // 方向锁定（带死区）
        if (directionLock) {
            var deadZone = maxDist * deadZoneRatio;
            if (dist < deadZone) {
                mainDirection = "";   // 死区内自由变向
            } else if (mainDirection === "") {
                if (Math.abs(dx) > Math.abs(dy))
                    mainDirection = "horizontal";
                else
                    mainDirection = "vertical";
            }
            if (mainDirection === "horizontal")
                dy = 0;
            else if (mainDirection === "vertical")
                dx = 0;
        }

        // 输出值 -100 ~ 100
        var maxOut = 100;
        var outX = (dx / maxDist) * maxOut;
        var outY = -(dy / maxDist) * maxOut;

        // 更新旋钮位置
        knob.x = centerX + dx - knobRadius;
        knob.y = centerY + dy - knobRadius;

        outputX = Math.round(outX);
        outputY = Math.round(outY);
        joystick.joystickValueChanged(outputX, outputY);
    }
}