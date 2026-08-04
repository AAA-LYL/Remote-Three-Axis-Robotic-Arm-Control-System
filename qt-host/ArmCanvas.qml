import QtQuick 2.15
import Robot.Arm 1.0

Canvas {
    id: armCanvas
    width: 220; height: 400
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

        var points = [
            {x:0, y:0}, {x:0, y:h}, {x:elbowX, y:elbowY},
            {x:wristX, y:wristY}, {x:tipX, y:tipY}
        ];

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
            ctx.beginPath();
            ctx.arc(mapX(j.x), mapY(j.y), 4, 0, 2*Math.PI);
            ctx.fillStyle = "#f38ba8";
            ctx.fill();
        });

        ctx.strokeStyle = "#f9e2af"; ctx.lineWidth = 2;
        var tsx = mapX(tipX), tsy = mapY(tipY);
        ctx.beginPath();
        ctx.moveTo(tsx, tsy);
        ctx.lineTo(tsx - 8, tsy + 8);
        ctx.moveTo(tsx, tsy);
        ctx.lineTo(tsx + 8, tsy + 8);
        ctx.stroke()    ;
    }

    Connections {
        target: Backend
        function onAnglesChanged() { armCanvas.requestPaint(); }
    }
}