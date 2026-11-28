#pragma once
#include <QDialog>

class SceneGraph;
class OpcUaServer;
class QCheckBox;
class QSpinBox;
class QComboBox;
class QLabel;
class QLineEdit;
class QTableWidget;

// Tools › OPC UA Server: runs the OPC UA server and lists the nodes a client
// sees (every signal, actuator, sequence and part flow value, by name), with
// live values, so they can be copied or exported for the controller's tag
// mapping. Server settings are kept per machine (QSettings opcua/…).
class OpcUaDialog : public QDialog {
    Q_OBJECT
public:
    OpcUaDialog(SceneGraph* scene, OpcUaServer* server, QWidget* parent = nullptr);

    // Starts the server if it was left running last time
    static void restore(OpcUaServer* server);

private:
    void applyServer();
    void rebuildTable();
    void refreshValues();
    void updateStatus();
    void copySelected();
    void exportCsv();

    SceneGraph*   m_scene;
    OpcUaServer*  m_server;
    QCheckBox*    m_run = nullptr;
    QSpinBox*     m_port = nullptr;
    QComboBox*    m_bind = nullptr;
    QLabel*       m_status = nullptr;
    QLineEdit*    m_filter = nullptr;
    QTableWidget* m_table = nullptr;
};
