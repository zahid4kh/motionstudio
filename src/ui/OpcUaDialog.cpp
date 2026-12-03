#include "OpcUaDialog.h"
#include "FirewallHint.h"
#include "Theme.h"
#include "io/OpcUaServer.h"
#include "scene/SceneGraph.h"
#include <QApplication>
#include <QCheckBox>
#include <QClipboard>
#include <QComboBox>
#include <QDialogButtonBox>
#include <QFile>
#include <QFileDialog>
#include <QFileInfo>
#include <QHBoxLayout>
#include <QHeaderView>
#include <QLabel>
#include <QLineEdit>
#include <QPushButton>
#include <QSettings>
#include <QSpinBox>
#include <QTableWidget>
#include <QTimer>
#include <QVBoxLayout>
#include <set>

namespace {
enum Col { C_Node, C_Path, C_Type, C_Access, C_Value, C_Count };

QString typeText(SignalType t) {
    return t == SignalType::Bool ? "Boolean" : t == SignalType::Int ? "Int32" : "Double";
}
} // namespace

void OpcUaDialog::restore(OpcUaServer* server) {
    QSettings s("MotionStudio", "MotionStudio");
    if (!s.value("opcua/enabled", false).toBool()) return;
    server->start(quint16(s.value("opcua/port", OpcUaServer::kDefaultPort).toInt()),
                  s.value("opcua/anyInterface", false).toBool() ? QHostAddress::Any : QHostAddress::LocalHost);
}

OpcUaDialog::OpcUaDialog(SceneGraph* scene, OpcUaServer* server, QWidget* parent)
    : QDialog(parent), m_scene(scene), m_server(server)
{
    setWindowTitle("OPC UA Server");
    setMinimumSize(760, 520);
    auto* vb = new QVBoxLayout(this);
    vb->setContentsMargins(18, 16, 18, 16);
    vb->setSpacing(10);

    auto* title = new QLabel("OPC UA Server");
    title->setObjectName("dialogTitle");
    vb->addWidget(title);
    auto* sub = new QLabel("Let a PLC (TwinCAT, CODESYS …), an HMI or any OPC UA client drive the model. "
                           "Every signal, actuator, sequence and part flow value is a node named like in "
                           "expressions (<b>ns=1;s=Start</b>, <b>ns=1;s=J1.pos</b>), in automation units "
                           "(m, deg, s). Clients write <b>Input</b> signals; a written value is held across "
                           "Reset like a PLC output. <b>Simulation</b> has Play, Pause and Reset methods.");
    sub->setObjectName("hint");
    sub->setWordWrap(true);
    vb->addWidget(sub);

    auto* row = new QHBoxLayout;
    QSettings s("MotionStudio", "MotionStudio");
    m_run = new QCheckBox("Run the server");
    m_run->setChecked(m_server->isListening());
    m_port = new QSpinBox;
    m_port->setRange(1, 65535);
    m_port->setValue(m_server->isListening() ? m_server->port()
                                             : s.value("opcua/port", OpcUaServer::kDefaultPort).toInt());
    m_port->setToolTip("4840 is the standard OPC UA port");
    m_bind = new QComboBox;
    m_bind->addItem("This computer only", false);
    m_bind->addItem("All network interfaces", true);
    m_bind->setCurrentIndex(s.value("opcua/anyInterface", false).toBool() ? 1 : 0);
    m_bind->setToolTip("All network interfaces lets a PLC or HMI on another machine connect");
    row->addWidget(m_run);
    row->addSpacing(12);
    row->addWidget(new QLabel("Port"));
    row->addWidget(m_port);
    row->addWidget(m_bind);
    row->addStretch();
    vb->addLayout(row);
    vb->addWidget(makeFirewallHint(m_bind));
    m_status = new QLabel;
    m_status->setWordWrap(true);
    m_status->setTextInteractionFlags(Qt::TextSelectableByMouse);
    vb->addWidget(m_status);

    m_filter = new QLineEdit;
    m_filter->setPlaceholderText("Filter nodes…");
    m_filter->setClearButtonEnabled(true);
    vb->addWidget(m_filter);

    m_table = new QTableWidget(0, C_Count);
    m_table->setHorizontalHeaderLabels({"Node ID", "Browse path", "Type", "Access", "Value"});
    m_table->verticalHeader()->hide();
    m_table->setAlternatingRowColors(true);
    m_table->setEditTriggers(QAbstractItemView::NoEditTriggers);
    m_table->setSelectionBehavior(QAbstractItemView::SelectRows);
    m_table->setSelectionMode(QAbstractItemView::ExtendedSelection);
    m_table->horizontalHeader()->setSectionResizeMode(QHeaderView::ResizeToContents);
    m_table->horizontalHeader()->setStretchLastSection(true);
    m_table->verticalHeader()->setDefaultSectionSize(24);
    vb->addWidget(m_table, 1);

    auto* bar = new QHBoxLayout;
    auto* copy = new QPushButton(Theme::icon("copy"), "Copy Node IDs");
    copy->setToolTip("Copy the selected rows' node ids (ns=1;s=…), one per line");
    auto* save = new QPushButton(Theme::icon("download"), "Export Tag List…");
    save->setToolTip("Save every node as CSV (NodeId, BrowsePath, DataType, Access, Description) for the controller's tag mapping");
    auto* btns = new QDialogButtonBox(QDialogButtonBox::Close);
    bar->addWidget(copy);
    bar->addWidget(save);
    bar->addStretch();
    bar->addWidget(btns);
    vb->addLayout(bar);

    const bool available = OpcUaServer::available();
    m_run->setEnabled(available);
    m_port->setEnabled(available);
    m_bind->setEnabled(available);

    connect(btns, &QDialogButtonBox::rejected, this, &QDialog::reject);
    connect(m_run, &QCheckBox::toggled, this, &OpcUaDialog::applyServer);
    connect(m_port, &QSpinBox::editingFinished, this, [this]{ if (m_run->isChecked()) applyServer(); });
    connect(m_bind, &QComboBox::currentIndexChanged, this, [this]{ if (m_run->isChecked()) applyServer(); });
    connect(m_filter, &QLineEdit::textChanged, this, &OpcUaDialog::rebuildTable);
    connect(copy, &QPushButton::clicked, this, &OpcUaDialog::copySelected);
    connect(save, &QPushButton::clicked, this, &OpcUaDialog::exportCsv);
    connect(m_table, &QTableWidget::cellDoubleClicked, this, [this](int r, int) {
        if (auto* it = m_table->item(r, C_Node)) QApplication::clipboard()->setText(it->text());
    });
    connect(m_scene, &SceneGraph::automationChanged, this, &OpcUaDialog::rebuildTable);
    connect(m_server, &OpcUaServer::sessionsChanged, this, &OpcUaDialog::updateStatus);
    auto* poll = new QTimer(this);
    poll->setInterval(250);
    connect(poll, &QTimer::timeout, this, &OpcUaDialog::refreshValues);
    poll->start();

    rebuildTable();
    updateStatus();
}

void OpcUaDialog::applyServer() {
    QSettings s("MotionStudio", "MotionStudio");
    s.setValue("opcua/port", m_port->value());
    s.setValue("opcua/anyInterface", m_bind->currentData().toBool());
    s.setValue("opcua/enabled", m_run->isChecked());
    if (!m_run->isChecked()) {
        m_server->stop();
    } else if (!m_server->start(quint16(m_port->value()),
                                m_bind->currentData().toBool() ? QHostAddress::Any : QHostAddress::LocalHost)) {
        const QSignalBlocker block(m_run);
        m_run->setChecked(false);
        s.setValue("opcua/enabled", false);
    }
    updateStatus();
    refreshValues();
}

void OpcUaDialog::updateStatus() {
    const Theme::Colors& c = Theme::colors();
    QString text;
    if (!OpcUaServer::available())
        text = QString("<span style='color:%1'>This build has no OPC UA (configured with -DMOTIONSTUDIO_OPCUA=OFF).</span>")
                   .arg(Theme::css(c.danger));
    else if (m_server->isListening()) {
        const int n = m_server->sessionCount();
        text = QString("<span style='color:%1'>● Listening on %2</span> — %3 session%4. "
                       "No security: anonymous, unencrypted.")
                   .arg(Theme::css(c.success), m_server->endpointUrl().toHtmlEscaped()).arg(n).arg(n == 1 ? "" : "s");
    } else if (!m_server->lastError().isEmpty())
        text = QString("<span style='color:%1'>Could not start: %2</span>").arg(Theme::css(c.danger), m_server->lastError().toHtmlEscaped());
    else
        text = QString("<span style='color:%1'>Stopped.</span> Values are live while the simulation runs; "
                       "while it is stopped, reads return initial values.").arg(Theme::css(c.muted));
    m_status->setText(text);
}

void OpcUaDialog::rebuildTable() {
    std::set<QString> selected;
    for (const auto& idx : m_table->selectionModel()->selectedRows())
        if (auto* it = m_table->item(idx.row(), C_Node)) selected.insert(it->data(Qt::UserRole).toString());
    m_table->setRowCount(0);
    const QString filter = m_filter->text().trimmed();
    int r = 0;
    for (const auto& n : OpcUaServer::buildNodes(*m_scene)) {
        if (!filter.isEmpty() && !n.nodeId.contains(filter, Qt::CaseInsensitive) && !n.path.contains(filter, Qt::CaseInsensitive))
            continue;
        m_table->insertRow(r);
        auto* id = new QTableWidgetItem("ns=1;s=" + n.nodeId);
        id->setData(Qt::UserRole, n.nodeId);
        id->setToolTip(n.description + "\nDouble-click to copy the node id");
        if (n.writable) { QFont f = id->font(); f.setBold(true); id->setFont(f); }
        m_table->setItem(r, C_Node, id);
        auto* path = new QTableWidgetItem(n.path);
        path->setToolTip(n.description);
        m_table->setItem(r, C_Path, path);
        m_table->setItem(r, C_Type, new QTableWidgetItem(typeText(n.type)));
        m_table->setItem(r, C_Access, new QTableWidgetItem(n.writable ? "read/write" : "read"));
        auto* value = new QTableWidgetItem;
        value->setData(Qt::UserRole, int(n.type));
        m_table->setItem(r, C_Value, value);
        if (selected.count(n.nodeId)) m_table->selectRow(r);
        ++r;
    }
    refreshValues();
}

void OpcUaDialog::refreshValues() {
    const bool live = m_server->isListening();
    for (int r = 0; r < m_table->rowCount(); ++r) {
        auto* id = m_table->item(r, C_Node);
        auto* item = m_table->item(r, C_Value);
        if (!id || !item) continue;
        QString text;
        if (live) {
            bool ok = false;
            SignalType t = SignalType::Real;
            const double v = m_server->readNode(id->data(Qt::UserRole).toString(), &t, &ok);
            if (ok) text = t == SignalType::Bool ? (v != 0.0 ? "true" : "false")
                         : t == SignalType::Int ? QString::number(qint64(v)) : QString::number(v, 'g', 6);
        }
        if (item->text() != text) item->setText(text);
    }
}

void OpcUaDialog::copySelected() {
    QStringList ids;
    for (const auto& idx : m_table->selectionModel()->selectedRows())
        if (auto* it = m_table->item(idx.row(), C_Node)) ids << it->text();
    if (ids.isEmpty())   // nothing selected: every row shown
        for (int r = 0; r < m_table->rowCount(); ++r)
            if (auto* it = m_table->item(r, C_Node)) ids << it->text();
    QApplication::clipboard()->setText(ids.join('\n'));
}

void OpcUaDialog::exportCsv() {
    QSettings s("MotionStudio", "MotionStudio");
    const QString path = QFileDialog::getSaveFileName(this, "Export OPC UA Tag List",
                                                      s.value("opcua/exportDir").toString() + "/opcua-tags.csv",
                                                      "CSV (*.csv)");
    if (path.isEmpty()) return;
    QFile f(path);
    if (!f.open(QIODevice::WriteOnly | QIODevice::Text | QIODevice::Truncate)) {
        m_status->setText(QString("<span style='color:%1'>Can't write %2</span>")
                              .arg(Theme::css(Theme::colors().danger), path.toHtmlEscaped()));
        return;
    }
    f.write(OpcUaServer::nodeListCsv(*m_scene).toUtf8());
    s.setValue("opcua/exportDir", QFileInfo(path).absolutePath());
}
