#include "OpcUaClientPanel.h"
#include "Theme.h"
#include "io/OpcUaServer.h"
#include <QApplication>
#include <QClipboard>
#include <QHBoxLayout>
#include <QHeaderView>
#include <QKeyEvent>
#include <QLabel>
#include <QLineEdit>
#include <QMenu>
#include <QPushButton>
#include <QSettings>
#include <QShortcut>
#include <QSplitter>
#include <QTableWidget>
#include <QTreeWidget>
#include <QTreeWidgetItemIterator>
#include <QUrl>
#include <QVBoxLayout>

namespace {

enum Role { R_Id = Qt::UserRole, R_Kind, R_Browsed, R_Writable, R_Last };
enum Col { C_Name, C_Value, C_Type, C_Count };

const char* kDefaultUrl = "opc.tcp://localhost:4840";

QString iconFor(OpcUaClient::NodeKind k) {
    switch (k) {
        case OpcUaClient::NodeKind::Object:   return "boxes";
        case OpcUaClient::NodeKind::Variable: return "variable";
        case OpcUaClient::NodeKind::Method:   return "zap";
        case OpcUaClient::NodeKind::Other:    return "circle-dot";
    }
    return "circle-dot";
}

QString valueText(const QVariant& v, const QString& type) {
    if (!v.isValid()) return "—";
    if (type == "Boolean") return v.toBool() ? "true" : "false";
    if (type == "Float" || type == "Double") return QString::number(v.toDouble(), 'g', 7);
    return v.toString();
}

} // namespace

OpcUaClientPanel::OpcUaClientPanel(OpcUaServer* localServer, QWidget* parent)
    : QWidget(parent), m_localServer(localServer)
{
    auto* vb = new QVBoxLayout(this);
    vb->setContentsMargins(10, 4, 10, 6);
    vb->setSpacing(6);

    auto* row = new QHBoxLayout;
    m_url = new QLineEdit(QSettings("MotionStudio", "MotionStudio").value("opcuaClient/url", kDefaultUrl).toString());
    m_url->setPlaceholderText(kDefaultUrl);
    m_url->setToolTip("The server's endpoint: this app's own (Tools › OPC UA Server) or a PLC's, e.g. opc.tcp://192.168.0.10:4840");
    m_connect = new QPushButton(Theme::icon("link"), "Connect");
    m_connect->setObjectName("primaryButton");
    row->addWidget(m_url, 1);
    row->addWidget(m_connect);
    vb->addLayout(row);

    m_status = new QLabel;
    m_status->setWordWrap(true);
    m_status->setTextFormat(Qt::RichText);
    vb->addWidget(m_status);
    m_startLocal = new QPushButton(Theme::icon("play"), "Start MotionStudio's OPC UA Server");
    m_startLocal->setToolTip("Start this app's server on the address's port (Tools › OPC UA Server) and connect to it");
    m_startLocal->hide();
    vb->addWidget(m_startLocal);

    // Simulation buttons, when the server is MotionStudio
    m_simBar = new QWidget;
    auto* sb = new QHBoxLayout(m_simBar);
    sb->setContentsMargins(0, 0, 0, 0);
    sb->setSpacing(6);
    auto* simLabel = new QLabel("Simulation");
    simLabel->setObjectName("fieldLabel");
    sb->addWidget(simLabel);
    for (const auto& [icon, name] : {std::pair{"play", "Play"}, std::pair{"pause", "Pause"}, std::pair{"rotate-ccw", "Reset"}}) {
        auto* b = new QPushButton(Theme::icon(icon), name);
        b->setToolTip(QString("Call the server's Simulation › %1 method").arg(name));
        connect(b, &QPushButton::clicked, this, [this, n = QString(name)] { m_client.call(simulationId({}), simulationId(n)); });
        sb->addWidget(b);
    }
    sb->addStretch();
    m_simBar->hide();
    vb->addWidget(m_simBar);

    auto* split = new QSplitter(Qt::Vertical);
    split->setChildrenCollapsible(false);
    auto* browseBox = new QWidget;
    auto* bl = new QVBoxLayout(browseBox);
    bl->setContentsMargins(0, 0, 0, 0);
    bl->setSpacing(4);
    auto* browseLabel = new QLabel("Nodes — double-click a value to watch it, a method to call it");
    browseLabel->setObjectName("hint");
    browseLabel->setWordWrap(true);
    bl->addWidget(browseLabel);
    m_tree = new QTreeWidget;
    m_tree->setHeaderHidden(true);
    m_tree->setContextMenuPolicy(Qt::CustomContextMenu);
    m_tree->setUniformRowHeights(true);
    bl->addWidget(m_tree, 1);
    split->addWidget(browseBox);

    auto* watchBox = new QWidget;
    auto* wl = new QVBoxLayout(watchBox);
    wl->setContentsMargins(0, 0, 0, 0);
    wl->setSpacing(4);
    auto* watchLabel = new QLabel("Watch — tick a Boolean to write it, double-click a number to type one");
    watchLabel->setObjectName("hint");
    watchLabel->setWordWrap(true);
    wl->addWidget(watchLabel);
    m_watch = new QTableWidget(0, C_Count);
    m_watch->setHorizontalHeaderLabels({"Name", "Value", "Type"});
    m_watch->verticalHeader()->hide();
    m_watch->verticalHeader()->setDefaultSectionSize(24);
    m_watch->setAlternatingRowColors(true);
    m_watch->setSelectionBehavior(QAbstractItemView::SelectRows);
    m_watch->setEditTriggers(QAbstractItemView::DoubleClicked | QAbstractItemView::EditKeyPressed);
    m_watch->setContextMenuPolicy(Qt::CustomContextMenu);
    m_watch->horizontalHeader()->setSectionResizeMode(C_Name, QHeaderView::Stretch);
    m_watch->horizontalHeader()->setSectionResizeMode(C_Value, QHeaderView::ResizeToContents);
    m_watch->horizontalHeader()->setSectionResizeMode(C_Type, QHeaderView::ResizeToContents);
    wl->addWidget(m_watch, 1);
    split->addWidget(watchBox);
    split->setStretchFactor(0, 2);
    split->setStretchFactor(1, 3);
    vb->addWidget(split, 1);

    auto* del = new QShortcut(QKeySequence::Delete, m_watch, nullptr, nullptr, Qt::WidgetShortcut);
    connect(del, &QShortcut::activated, this, &OpcUaClientPanel::removeSelectedWatches);

    connect(m_connect, &QPushButton::clicked, this, &OpcUaClientPanel::toggleConnection);
    connect(m_url, &QLineEdit::returnPressed, this, [this] { if (!m_client.isConnected()) toggleConnection(); });
    connect(m_startLocal, &QPushButton::clicked, this, [this] {
        const quint16 port = localPort();
        if (!m_localServer || !port) return;
        if (!m_localServer->start(port, QHostAddress::LocalHost)) {
            setStatus("Can't start the server: " + m_localServer->lastError().toHtmlEscaped(), "danger");
            return;
        }
        QSettings s("MotionStudio", "MotionStudio");
        s.setValue("opcua/enabled", true);
        s.setValue("opcua/port", port);
        toggleConnection();
    });
    connect(&m_client, &OpcUaClient::connectionChanged, this, &OpcUaClientPanel::onConnection);
    connect(&m_client, &OpcUaClient::browsed, this, &OpcUaClientPanel::onBrowsed);
    connect(&m_client, &OpcUaClient::watched, this, &OpcUaClientPanel::onWatched);
    connect(&m_client, &OpcUaClient::valueChanged, this, &OpcUaClientPanel::onValue);
    connect(&m_client, &OpcUaClient::written, this, [this](const QString& id, const QString& error) {
        if (error.isEmpty()) return;
        setStatus(QString("Can't write %1: %2").arg(id, error).toHtmlEscaped(), "danger");
        const int r = rowOf(id);   // show the value the server still has
        if (r >= 0) onValue(id, m_watch->item(r, C_Value)->data(R_Last), m_types.value(id), {});
    });
    connect(&m_client, &OpcUaClient::called, this, [this](const QString& id, const QString& error) {
        if (!error.isEmpty()) setStatus(QString("Can't call %1: %2").arg(id, error).toHtmlEscaped(), "danger");
    });
    connect(m_tree, &QTreeWidget::itemExpanded, this, [this](QTreeWidgetItem* it) {
        if (!it->data(0, R_Browsed).toBool()) m_client.browse(it->data(0, R_Id).toString());
    });
    connect(m_tree, &QTreeWidget::itemDoubleClicked, this, [this](QTreeWidgetItem* it, int) { activate(it); });
    connect(m_tree, &QTreeWidget::customContextMenuRequested, this, &OpcUaClientPanel::treeMenu);
    connect(m_watch, &QTableWidget::customContextMenuRequested, this, &OpcUaClientPanel::watchMenu);
    connect(m_watch, &QTableWidget::itemChanged, this, &OpcUaClientPanel::onItemChanged);
    connect(Theme::notifier(), &Theme::Notifier::changed, this, &OpcUaClientPanel::updateControls);

    m_watchIds = QSettings("MotionStudio", "MotionStudio").value("opcuaClient/watch").toStringList();
    setStatus("Not connected. Enter the server's address and press Connect.", "muted");
    updateControls();
}

// ── Connection ───────────────────────────────────────────────────────────────

void OpcUaClientPanel::toggleConnection() {
    if (m_client.isConnected()) {
        m_client.disconnectFromServer();
        return;
    }
    QString url = m_url->text().trimmed();
    if (url.isEmpty()) url = kDefaultUrl;
    if (!url.startsWith("opc.tcp://")) url = "opc.tcp://" + url;
    m_url->setText(url);
    QSettings("MotionStudio", "MotionStudio").setValue("opcuaClient/url", url);
    m_startLocal->hide();
    m_connect->setEnabled(false);
    setStatus(QString("Connecting to %1 …").arg(url.toHtmlEscaped()), "muted");
    m_client.connectTo(url);
}

void OpcUaClientPanel::onConnection(bool connected, const QString& message) {
    m_connect->setEnabled(true);
    m_tree->clear();
    m_watch->setRowCount(0);
    m_types.clear();
    m_watchAllPending.clear();
    m_restoring.clear();
    if (!connected) {
        setStatus(message.toHtmlEscaped(), message == "Disconnected" ? "muted" : "danger");
        m_startLocal->setVisible(message.startsWith("Nothing answers") && m_localServer && localPort()
                                 && !m_localServer->isListening());
        updateControls();
        return;
    }
    setStatus("● " + message.toHtmlEscaped(), "success");
    // The tree starts at Objects; MotionStudio's own folder opens by itself
    auto* root = new QTreeWidgetItem(m_tree, {"Objects"});
    root->setData(0, R_Id, OpcUaClient::kObjectsFolder);
    root->setData(0, R_Kind, int(OpcUaClient::NodeKind::Object));
    root->setIcon(0, Theme::icon("boxes"));
    root->setChildIndicatorPolicy(QTreeWidgetItem::ShowIndicator);
    root->setExpanded(true);
    // Watch what was watched before; values this server doesn't have (another
    // project's) are skipped quietly and stay in the list for when it does.
    // A MotionStudio connection with nothing to show watches its signals.
    if (m_watchIds.isEmpty()) watchSignals();
    for (const QString& id : m_watchIds) {
        m_restoring.insert(id);
        m_client.watch(id);
    }
    updateControls();
}

void OpcUaClientPanel::watchSignals() {
    if (m_client.motionStudioNamespace() < 0) return;
    const QString signalsId = QString("ns=%1;s=/Signals").arg(m_client.motionStudioNamespace());
    m_watchAllPending.insert(signalsId);
    m_client.browse(signalsId);
}

// ── Browsing ─────────────────────────────────────────────────────────────────

void OpcUaClientPanel::onBrowsed(const QString& parentId, const QList<OpcUaClient::BrowseItem>& children, const QString& error) {
    if (!error.isEmpty()) setStatus(QString("Can't browse %1: %2").arg(parentId, error).toHtmlEscaped(), "danger");
    if (m_watchAllPending.remove(parentId)) {
        for (const auto& c : children)
            if (c.kind == OpcUaClient::NodeKind::Variable) addWatch(c.nodeId);
    }
    const int ms = m_client.motionStudioNamespace();
    for (QTreeWidgetItemIterator it(m_tree); *it; ++it) {
        QTreeWidgetItem* item = *it;
        if (item->data(0, R_Id).toString() != parentId || item->data(0, R_Browsed).toBool()) continue;
        item->setData(0, R_Browsed, true);
        for (const auto& c : children) {
            auto* child = new QTreeWidgetItem(item, {c.name});
            child->setData(0, R_Id, c.nodeId);
            child->setData(0, R_Kind, int(c.kind));
            child->setIcon(0, Theme::icon(iconFor(c.kind)));
            child->setToolTip(0, c.nodeId);
            if (c.kind == OpcUaClient::NodeKind::Object || c.kind == OpcUaClient::NodeKind::Variable)
                child->setChildIndicatorPolicy(QTreeWidgetItem::ShowIndicator);
            if (ms >= 0 && c.nodeId == QString("ns=%1;s=/").arg(ms)) child->setExpanded(true);
        }
        item->setChildIndicatorPolicy(QTreeWidgetItem::DontShowIndicatorWhenChildless);
        break;
    }
}

void OpcUaClientPanel::activate(QTreeWidgetItem* item) {
    const auto kind = OpcUaClient::NodeKind(item->data(0, R_Kind).toInt());
    if (kind == OpcUaClient::NodeKind::Variable) addWatch(item->data(0, R_Id).toString());
    else if (kind == OpcUaClient::NodeKind::Method && item->parent())
        m_client.call(item->parent()->data(0, R_Id).toString(), item->data(0, R_Id).toString());
}

void OpcUaClientPanel::watchAllBelow(QTreeWidgetItem* item) {
    const QString id = item->data(0, R_Id).toString();
    m_watchAllPending.insert(id);
    m_client.browse(id);
}

void OpcUaClientPanel::treeMenu(const QPoint& pos) {
    QTreeWidgetItem* item = m_tree->itemAt(pos);
    if (!item) return;
    const auto kind = OpcUaClient::NodeKind(item->data(0, R_Kind).toInt());
    QMenu menu(this);
    if (kind == OpcUaClient::NodeKind::Variable)
        menu.addAction(Theme::icon("eye"), "Watch", this, [this, item] { activate(item); });
    if (kind == OpcUaClient::NodeKind::Method)
        menu.addAction(Theme::icon("zap"), "Call", this, [this, item] { activate(item); });
    if (kind == OpcUaClient::NodeKind::Object || kind == OpcUaClient::NodeKind::Variable)
        menu.addAction(Theme::icon("list-tree"), "Watch All Values Below", this, [this, item] { watchAllBelow(item); });
    menu.addAction(Theme::icon("copy"), "Copy Node ID", this, [item] {
        QApplication::clipboard()->setText(item->data(0, R_Id).toString());
    });
    menu.exec(m_tree->viewport()->mapToGlobal(pos));
}

// ── Watching ─────────────────────────────────────────────────────────────────

void OpcUaClientPanel::addWatch(const QString& nodeId) {
    if (!m_watchIds.contains(nodeId)) {
        m_watchIds << nodeId;
        saveWatchList();
    }
    if (rowOf(nodeId) < 0) m_client.watch(nodeId);
}

int OpcUaClientPanel::rowOf(const QString& nodeId) const {
    for (int r = 0; r < m_watch->rowCount(); ++r)
        if (m_watch->item(r, C_Name) && m_watch->item(r, C_Name)->data(R_Id).toString() == nodeId) return r;
    return -1;
}

void OpcUaClientPanel::onWatched(const QString& nodeId, const QString& name, bool writable, const QString& error) {
    const bool restored = m_restoring.remove(nodeId);
    if (!error.isEmpty()) {
        if (restored && error.contains("BadNodeIdUnknown")) {
            // Not on this server (another project's value): skip it quietly
            if (m_restoring.isEmpty() && m_watch->rowCount() == 0) watchSignals();
            return;
        }
        m_watchIds.removeAll(nodeId);
        saveWatchList();
        setStatus(QString("Can't watch %1: %2").arg(nodeId, error).toHtmlEscaped(), "danger");
        return;
    }
    if (rowOf(nodeId) >= 0) return;
    // Rows in the watch list's order
    int r = 0;
    const int want = m_watchIds.indexOf(nodeId);
    while (r < m_watch->rowCount() && m_watchIds.indexOf(m_watch->item(r, C_Name)->data(R_Id).toString()) < want) ++r;
    m_updating = true;
    m_watch->insertRow(r);
    auto* n = new QTableWidgetItem(name);
    n->setData(R_Id, nodeId);
    n->setData(R_Writable, writable);
    n->setToolTip(nodeId + (writable ? "\nwritable" : "\nread only"));
    n->setFlags(Qt::ItemIsEnabled | Qt::ItemIsSelectable);
    if (writable) { QFont f = n->font(); f.setBold(true); n->setFont(f); }
    m_watch->setItem(r, C_Name, n);
    auto* v = new QTableWidgetItem("—");
    v->setFlags(Qt::ItemIsEnabled | Qt::ItemIsSelectable);
    m_watch->setItem(r, C_Value, v);
    auto* t = new QTableWidgetItem;
    t->setFlags(Qt::ItemIsEnabled | Qt::ItemIsSelectable);
    t->setForeground(Theme::colors().muted);
    m_watch->setItem(r, C_Type, t);
    m_updating = false;
}

void OpcUaClientPanel::onValue(const QString& nodeId, const QVariant& value, const QString& type, const QString& status) {
    const int r = rowOf(nodeId);
    if (r < 0) return;
    m_types[nodeId] = type;
    const bool writable = m_watch->item(r, C_Name)->data(R_Writable).toBool();
    QTableWidgetItem* v = m_watch->item(r, C_Value);
    m_updating = true;
    v->setData(R_Last, value);
    if (type == "Boolean" && writable) {
        v->setFlags(Qt::ItemIsEnabled | Qt::ItemIsSelectable | Qt::ItemIsUserCheckable);
        v->setCheckState(value.toBool() ? Qt::Checked : Qt::Unchecked);
    } else {
        Qt::ItemFlags f = Qt::ItemIsEnabled | Qt::ItemIsSelectable;
        if (writable) f |= Qt::ItemIsEditable;
        v->setFlags(f);
    }
    v->setText(status.isEmpty() ? valueText(value, type) : status);
    v->setToolTip(writable ? (type == "Boolean" ? "Tick to write true, untick for false" : "Double-click to type a new value")
                           : "Read only");
    m_watch->item(r, C_Type)->setText(type);
    m_updating = false;
}

void OpcUaClientPanel::onItemChanged(QTableWidgetItem* item) {
    if (m_updating || item->column() != C_Value) return;
    const QString id = m_watch->item(item->row(), C_Name)->data(R_Id).toString();
    const QString type = m_types.value(id);
    if (type == "Boolean") {
        const bool on = item->checkState() == Qt::Checked;
        m_updating = true;
        item->setText(on ? "true" : "false");
        m_updating = false;
        m_client.write(id, on, type);
    } else {
        m_client.write(id, item->text().trimmed(), type);
    }
}

void OpcUaClientPanel::removeSelectedWatches() {
    QList<int> rows;
    for (const auto& idx : m_watch->selectionModel()->selectedRows()) rows << idx.row();
    std::sort(rows.begin(), rows.end(), std::greater<int>());
    for (int r : rows) {
        const QString id = m_watch->item(r, C_Name)->data(R_Id).toString();
        m_client.unwatch(id);
        m_watchIds.removeAll(id);
        m_watch->removeRow(r);
    }
    saveWatchList();
}

void OpcUaClientPanel::watchMenu(const QPoint& pos) {
    QMenu menu(this);
    const bool any = !m_watch->selectionModel()->selectedRows().isEmpty();
    menu.addAction(Theme::icon("x"), "Remove", this, &OpcUaClientPanel::removeSelectedWatches)->setEnabled(any);
    menu.addAction(Theme::icon("copy"), "Copy Node IDs", this, [this] {
        QStringList ids;
        for (const auto& idx : m_watch->selectionModel()->selectedRows())
            ids << m_watch->item(idx.row(), C_Name)->data(R_Id).toString();
        QApplication::clipboard()->setText(ids.join('\n'));
    })->setEnabled(any);
    menu.addSeparator();
    menu.addAction(Theme::icon("eraser"), "Clear the List", this, [this] {
        for (const QString& id : m_watchIds) m_client.unwatch(id);
        m_watchIds.clear();
        m_watch->setRowCount(0);
        saveWatchList();
    });
    menu.exec(m_watch->viewport()->mapToGlobal(pos));
}

void OpcUaClientPanel::saveWatchList() {
    QSettings("MotionStudio", "MotionStudio").setValue("opcuaClient/watch", m_watchIds);
}

// ── Helpers ──────────────────────────────────────────────────────────────────

void OpcUaClientPanel::setStatus(const QString& html, const char* tone) {
    m_status->setProperty("statusHtml", html);
    m_status->setProperty("statusTone", tone ? QString(tone) : QString());
    updateControls();
}

void OpcUaClientPanel::updateControls() {
    const bool on = m_client.isConnected();
    m_connect->setText(on ? "Disconnect" : "Connect");
    m_connect->setIcon(Theme::icon(on ? "x" : "link", on ? Theme::Tint::Text : Theme::Tint::OnAccent));
    m_connect->setObjectName(on ? "" : "primaryButton");
    Theme::repolish(m_connect);
    m_url->setEnabled(!on);
    m_simBar->setVisible(on && m_client.motionStudioNamespace() >= 0);
    const Theme::Colors& c = Theme::colors();
    const QString tone = m_status->property("statusTone").toString();
    const QColor color = tone == "success" ? c.success : tone == "danger" ? c.danger : c.muted;
    m_status->setText(QString("<span style='color:%1'>%2</span>").arg(Theme::css(color), m_status->property("statusHtml").toString()));
}

quint16 OpcUaClientPanel::localPort() const {
    const QUrl u(m_url->text().trimmed());
    const QString host = u.host().toLower();
    if (host != "localhost" && host != "127.0.0.1" && host != "::1") return 0;
    return quint16(u.port(4840));
}

QString OpcUaClientPanel::simulationId(const QString& name) const {
    return QString("ns=%1;s=/Simulation%2").arg(m_client.motionStudioNamespace()).arg(name.isEmpty() ? QString() : "/" + name);
}
