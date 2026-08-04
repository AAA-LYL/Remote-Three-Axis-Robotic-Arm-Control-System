import QtQuick
import QtQuick.Controls
import QtQuick.Layouts

Item {
    id: root
    property var angles: [0.0,0.0,0.0,0.0,0.0,0.0]

    property real l1: 7.0
    property real l2: 10.5
    property real l3: 9.5
    property real l4: 16.0

    Canvas {
        id: canvas
        anchors.fill: parent
        onPaint: {
            let ctx = getContext("2d")
            let w = width, h = height
            ctx.clearRect(0, 0, w, h)

            let t2 = root.angles[1] * Math.PI / 180
            let t3 = root.angles[2] * Math.PI / 180
            let t4 = root.angles[3] * Math.PI / 180

            let p0 = {x: w/2, y: h - 20}
            let p1 = {x: p0.x, y: p0.y - root.l1}
            let p2 = {
                x: p1.x + root.l2 * Math.cos(t2),
                y: p1.y - root.l2 * Math.sin(t2)
            }
            let p3 = {
                x: p2.x + root.l3 * Math.cos(t2 + t3),
                y: p2.y - root.l3 * Math.sin(t2 + t3)
            }
            let p4 = {
                x: p3.x + root.l4 * Math.cos(t2 + t3 + t4),
                y: p3.y - root.l4 * Math.sin(t2 + t3 + t4)
            }

            ctx.fillStyle = "#444"
            ctx.fillRect(p0.x - 15, p0.y, 30, 15)

            ctx.strokeStyle = "#6c8cff"
            ctx.lineWidth = 4
            ctx.beginPath()
            ctx.moveTo(p0.x, p0.y)
            ctx.lineTo(p1.x, p1.y)
            ctx.lineTo(p2.x, p2.y)
            ctx.lineTo(p3.x, p3.y)
            ctx.lineTo(p4.x, p4.y)
            ctx.stroke()

            ctx.fillStyle = "#ffaa00"
            for (let p of [p0, p1, p2, p3, p4]) {
                ctx.beginPath()
                ctx.arc(p.x, p.y, 4, 0, 2*Math.PI)
                ctx.fill()
            }

            ctx.strokeStyle = "#ff5555"
            ctx.lineWidth = 3
            ctx.beginPath()
            ctx.moveTo(p4.x - 10, p4.y)
            ctx.lineTo(p4.x + 10, p4.y)
            ctx.stroke()
        }
    }

    onAnglesChanged: canvas.requestPaint()
}