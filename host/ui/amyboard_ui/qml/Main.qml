// The app shell: instance tabs, add/remove, presets, one page per instance (the declaration in
// zynwidgets' DeclView, else GenericPage), a status line.
import QtQuick
import QtQuick.Controls
import QtQuick.Layouts
import QtQuick.Window

ApplicationWindow {
    id: win
    required property var app
    width: 1000; height: 640; visible: true
    title: "AMYboard widgets"

    header: ToolBar {
        RowLayout {
            anchors.fill: parent
            ComboBox { id: plug; model: app.boardPlugins; Layout.preferredWidth: 180 }
            TextField { id: opts; placeholderText: "core=1 measure=1"; Layout.preferredWidth: 150 }
            Button { text: "Add on board"; enabled: plug.count > 0; onClicked: app.addBoard(plug.currentText, opts.text) }
            Button { text: "Add host"; enabled: app.hostAvailable; onClicked: app.addHost(plug.currentText) }
            ToolSeparator {}
            ComboBox {
                id: presets
                property var page: tabs.currentIndex >= 0 && tabs.currentIndex < app.pages.length ? app.pages[tabs.currentIndex] : null
                model: page ? page.presets : []
                enabled: count > 0
                displayText: count > 0 ? currentText : "no presets"
                onActivated: (i) => page.loadPreset(i)
                Layout.preferredWidth: 150
            }
            Button { text: "Remove"; enabled: app.pages.length > 0; onClicked: app.remove(tabs.currentIndex) }
            Item { Layout.fillWidth: true }
        }
    }

    ColumnLayout {
        anchors.fill: parent
        spacing: 0
        TabBar {
            id: tabs
            objectName: "tabs"
            Layout.fillWidth: true
            onCurrentIndexChanged: app.setCurrent(currentIndex)
            Repeater {
                model: app.pages
                TabButton { required property var modelData; text: modelData.title }
            }
        }
        StackLayout {
            id: stack
            Layout.fillWidth: true
            Layout.fillHeight: true
            currentIndex: tabs.currentIndex
            Repeater {
                model: app.pages
                Item {
                    required property var modelData
                    Loader {   // zynwidgets.standalone's WidgetPage (ticks itself), else DeclView
                        anchors.fill: parent
                        active: modelData.hasDecl
                        source: !modelData.hasDecl ? "" : app.widgetPageUrl !== "" ? app.widgetPageUrl : app.declViewUrl
                        onLoaded: {
                            if (app.widgetPageUrl !== "") {
                                item.theme = app.themeName
                                item.controller = modelData.controller
                            } else {
                                item.model = modelData.declModel
                            }
                            modelData.shown()
                        }
                    }
                    GenericPage { anchors.fill: parent; visible: !modelData.hasDecl; page: modelData }
                }
            }
        }
        Label {
            Layout.fillWidth: true
            padding: 4
            elide: Text.ElideRight
            text: app.status + (tabs.currentIndex >= 0 && tabs.currentIndex < app.pages.length
                                ? "  |  " + app.pages[tabs.currentIndex].statusText : "")
        }
    }
}
