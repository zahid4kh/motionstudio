#pragma once
#include <QList>
#include <QObject>
#include <QString>
#include <QVariant>

class QThread;
class OpcUaClientWorker;

// An OPC UA client for any server (MotionStudio's own, a PLC's, an HMI's),
// built on open62541. Every call is queued to a worker thread that owns the
// connection, so nothing here blocks, also not when the server is this
// app's own (iterated on the main thread). Results come back as signals.
//
// Node ids are strings in the standard notation: "ns=1;s=Start", "i=85",
// "ns=4;s=MAIN.bStart". Values are QVariants (bool, qint64, quint64,
// double, QString) with their OPC UA type name ("Boolean", "Int32" …).
// Without open62541 (no OPCUA_ENABLED) connecting fails with a message.
class OpcUaClient : public QObject {
    Q_OBJECT
public:
    enum class NodeKind { Object, Variable, Method, Other };
    struct BrowseItem {
        QString  nodeId;
        QString  name;          // display name
        NodeKind kind = NodeKind::Other;
    };

    explicit OpcUaClient(QObject* parent = nullptr);
    ~OpcUaClient() override;

    static bool available();
    static constexpr const char* kObjectsFolder = "i=85";

    void connectTo(const QString& url);
    void disconnectFromServer();
    bool isConnected() const { return m_connected; }
    QString url() const { return m_url; }
    // Index of MotionStudio's namespace (urn:motionstudio) on this server, or
    // -1: then Simulation Play/Pause/Reset are there
    int  motionStudioNamespace() const { return m_msNamespace; }

    void browse(const QString& nodeId);              // children → browsed()
    void watch(const QString& nodeId);               // → watched(), then valueChanged()s
    void unwatch(const QString& nodeId);
    // Writes with the given OPC UA type name (a watched node's type)
    void write(const QString& nodeId, const QVariant& value, const QString& type);
    void call(const QString& objectId, const QString& methodId);   // → called()

signals:
    void connectionChanged(bool connected, const QString& message);
    void browsed(const QString& parentId, const QList<OpcUaClient::BrowseItem>& children, const QString& error);
    void watched(const QString& nodeId, const QString& name, bool writable, const QString& error);
    void valueChanged(const QString& nodeId, const QVariant& value, const QString& type, const QString& status);
    void written(const QString& nodeId, const QString& error);
    void called(const QString& methodId, const QString& error);

private:
    friend class OpcUaClientWorker;
    QThread*           m_thread = nullptr;
    OpcUaClientWorker* m_worker = nullptr;
    bool               m_connected = false;
    QString            m_url;
    int                m_msNamespace = -1;
};

Q_DECLARE_METATYPE(OpcUaClient::BrowseItem)
