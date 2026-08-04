import QtQuick 2.15
import QtQuick.Controls 2.15
import QtQuick.Window 2.15

Window {
    id: mainWindow
    visible: true
    width: Screen.width
    height: Screen.height
    title: "机械臂遥控"
    color: "#1e1e2e"

    // 设计基准尺寸（你的界面就是按这个尺寸设计的）
    readonly property real designWidth: 1280
    readonly property real designHeight: 720

    Item {
        id: rootItem
        anchors.centerIn: parent          // 居中放置
        width: designWidth
        height: designHeight

        // 关键：按比例缩放，中心点不变
        scale: Math.min(parent.width / designWidth, parent.height / designHeight)
        transformOrigin: Item.Center     // 以中心为缩放原点，保证居中

        // 你的 StackView 放在这里面，所有页面自然等比缩放
        StackView {
            id: stackView
            anchors.fill: parent
        }
    }

    Component { id: mainPageComp; MainPage {} }
    Component { id: settingsPageComp; SettingsPage {} }
    Component { id: coordinatePageComp; CoordinatePage {} }

    Component.onCompleted: {
        mainWindow.contentOrientation = Qt.LandscapeOrientation;  // 横屏
        stackView.push(mainPageComp);
    }
}