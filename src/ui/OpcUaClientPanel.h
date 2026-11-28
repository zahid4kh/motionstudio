#pragma once
#include <QHash>
#include <QSet>
#include <QWidget>
#include "io/OpcUaClient.h"

class OpcUaServer;
class QLabel;
class QLineEdit;
class QPushButton;
class QTableWidget;
class QTableWidgetItem;
class QTreeWidget;
class QTreeWidgetItem;
class QWidget;

// The OPC UA Client panel (a dock): connects to any OPC UA server, browses
// its nodes, watches values live and writes them, like a small test HMI.
// Pointed at MotionStudio's own server it shows the model's signals with
// toggles and the Simulation Play / Pause / Reset buttons; pointed at a PLC
// it is the same window. The address and the watch list are remembered.
class OpcUaClientPanel : public QWidget {
    Q_OBJECT
public:
    // `localServer`: this app's server, which the panel offers to start when
    // the address is this computer and nothing answers
    explicit OpcUaClientPanel(OpcUaServer* localServer, QWidget* parent = nullptr);

private:
    void toggleConnection();
    void onConnection(bool connected, const QString& message);
    void onBrowsed(const QString& parentId, const QList<OpcUaClient::BrowseItem>& children, const QString& error);
    void onWatched(const QString& nodeId, const QString& name, bool writable, const QString& error);
    void onValue(const QString& nodeId, const QVariant& value, const QString& type, const QString& status);
    void onItemChanged(QTableWidgetItem* item);
    void addWatch(const QString& nodeId);
    void watchSignals();
    void removeSelectedWatches();
    void watchAllBelow(QTreeWidgetItem* item);
    void treeMenu(const QPoint& pos);
    void watchMenu(const QPoint& pos);
    void activate(QTreeWidgetItem* item);
    void saveWatchList();
    void setStatus(const QString& text, const char* tone = nullptr);
    void updateControls();
    int  rowOf(const QString& nodeId) const;
    quint16 localPort() const;   // the address's port when it is this computer, else 0
    QString simulationId(const QString& name) const;   // ns=N;s=/Simulation[/name]

    OpcUaClient   m_client;
    OpcUaServer*  m_localServer;
    QLineEdit*    m_url = nullptr;
    QPushButton*  m_connect = nullptr;
    QLabel*       m_status = nullptr;
    QPushButton*  m_startLocal = nullptr;
    QWidget*      m_simBar = nullptr;
    QTreeWidget*  m_tree = nullptr;
    QTableWidget* m_watch = nullptr;
    QStringList   m_watchIds;                 // in table order, kept across reconnects
    QHash<QString, QString> m_types;          // node id → OPC UA type of its last value
    QSet<QString> m_watchAllPending;          // folders whose variables to watch once browsed
    QSet<QString> m_restoring;                // saved watches asked for on connecting, not answered yet
    bool          m_updating = false;
};
