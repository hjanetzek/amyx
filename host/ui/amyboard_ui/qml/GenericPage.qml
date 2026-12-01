// A plugin without a declaration: every port as a slider / selector / read-only value.
import QtQuick
import QtQuick.Controls
import QtQuick.Layouts

ScrollView {
    id: root
    property var page: null
    clip: true
    ColumnLayout {
        width: root.availableWidth
        Repeater {
            model: root.page ? root.page.ports : []
            RowLayout {
                required property var modelData
                property var p: modelData
                Layout.fillWidth: true
                Label { text: p.group ? p.group + " / " + p.name : p.name; Layout.preferredWidth: 220; elide: Text.ElideRight }
                Slider {
                    visible: !p.output && p.labels.length === 0
                    Layout.fillWidth: true
                    from: p.min; to: p.max
                    stepSize: p.integer ? 1 : 0
                    value: root.page.rev >= 0 ? root.page.value(p.symbol) : 0
                    onMoved: root.page.setValue(p.symbol, value)
                }
                ComboBox {
                    visible: !p.output && p.labels.length > 0
                    Layout.fillWidth: true
                    model: p.labels
                    currentIndex: root.page.rev >= 0 ? p.ticks.indexOf(root.page.value(p.symbol)) : -1
                    onActivated: (i) => root.page.setValue(p.symbol, p.ticks[i])
                }
                Label {
                    Layout.preferredWidth: 160
                    text: root.page.rev >= 0 ? (root.page.text(p.symbol) || root.page.value(p.symbol).toFixed(p.integer ? 0 : 3)) : ""
                    color: p.output ? "steelblue" : palette.text
                }
            }
        }
    }
}
