#pragma once
#include <QObject>
#include <QHash>
#include <QHostAddress>
#include <QString>
#include <map>
#include <vector>
#include "../automation/Automation.h"

class QTimer;
class SceneGraph;
class SimulationEngine;
struct UA_Server;

// OPC UA server exposing the model to an external controller or HMI (TwinCAT,
// CODESYS, a soft PLC, UaExpert, FUXA …) for virtual commissioning. Built on
// open62541; without it (no OPCUA_ENABLED) start() fails with a message.
//
// Every symbol an expression can use is a variable node, in namespace
// kNamespaceUri, whose string node id is the symbol's own name:
//
//   Objects/MotionStudio/
//     Signals/<signal>                ns=1;s=Start          (Input: read/write)
//     Signals/<sensor>/x … rz         ns=1;s=Locator.x      (Position sensors)
//     Actuators/<actuator>/<field>    ns=1;s=J1.pos
//     Sequences/<sequence>/<field>    ns=1;s=PickPlace.running
//     PartFlow/<source or sink>/<f>   ns=1;s=Feeder.count
//     Simulation/Active|Running|Time  ns=1;s=/Simulation/Time
//     Simulation/Play()|Pause()|Reset()  methods, as the toolbar buttons
//
// Bool → Boolean, Int → Int32, Real → Double. Only Input signals are
// writable. A written value is held for that signal, like a PLC output, and
// applied again whenever the simulation starts, so a controller that writes
// only on change keeps its outputs across Reset. While the simulation is
// stopped, reads return the held or initial value (others 0).
//
// The address space follows the definitions: nodes are added and removed as
// signals, actuators … are; unchanged nodes stay, so subscriptions on them
// survive edits.
class OpcUaServer : public QObject {
    Q_OBJECT
public:
    static constexpr quint16 kDefaultPort = 4840;
    static constexpr int kActiveIterateMs = 5;    // network poll while a client is connected
    static constexpr int kIdleIterateMs = 50;     // and while none is (keeps an idle app quiet)
    static constexpr const char* kNamespaceUri = "urn:motionstudio";

    struct Node {
        QString    nodeId;      // string identifier in namespace 1
        QString    path;        // browse path below MotionStudio, "Actuators/J1/pos"
        SignalType type = SignalType::Real;
        bool       writable = false;
        QString    description;
    };

    OpcUaServer(SceneGraph* scene, SimulationEngine* sim, QObject* parent = nullptr);
    ~OpcUaServer() override;

    static bool available();   // compiled with open62541

    bool    start(quint16 port = kDefaultPort, const QHostAddress& address = QHostAddress::LocalHost);
    void    stop();
    bool    isListening() const { return m_server != nullptr; }
    quint16 port() const { return m_port; }
    // opc.tcp://host:port as a client should use it
    QString endpointUrl() const;
    int     sessionCount() const;
    QString lastError() const { return m_error; }

    // The variable nodes for the current definitions, in address-space order
    static std::vector<Node> buildNodes(const SceneGraph& scene);
    // The node list as CSV (NodeId;Path;Type;Access;Description), for
    // mapping tags on the controller side
    static QString nodeListCsv(const SceneGraph& scene);

    // Values held for Input signals written by clients (by signal name)
    const QHash<QString, double>& heldInputs() const { return m_held; }

signals:
    void sessionsChanged(int count);

private:
    void iterate();
    void syncAddressSpace();
    void applyHeld();

public:
    // Called by the open62541 callbacks (static trampolines in the .cpp)
    double readNode(const QString& nodeId, SignalType* type, bool* ok) const;
    bool   writeNode(const QString& nodeId, double v);
    void   logged(int level, const QString& message);
    void   simulationCommand(const QString& name);   // Play, Pause, Reset

private:
    SceneGraph*       m_scene;
    SimulationEngine* m_sim;
    UA_Server*        m_server = nullptr;
    QTimer*           m_timer = nullptr;
    quint16           m_port = 0;
    QHostAddress      m_address;
    QString           m_error;
    QString           m_startError;      // errors logged while starting
    int               m_sessions = 0;
    bool              m_syncQueued = false;
    unsigned short    m_ns = 1;
    // Nodes in the address space now: structural (objects, "/…" ids) and variables
    struct Live { bool variable = false; SignalType type = SignalType::Real; bool writable = false; QString parent; };
    std::map<QString, Live> m_live;
    QHash<QString, Node>    m_vars;      // variable node id → node
    QHash<QString, double>  m_held;
};
