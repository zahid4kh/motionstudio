#include "OpcUaServer.h"
#include "../automation/AutomationEngine.h"
#include "../physics/SimulationEngine.h"
#include "../scene/SceneGraph.h"
#include "TcpListen.h"
#include <QTcpServer>
#include <QTimer>
#include <QtGlobal>
#include <algorithm>
#include <cmath>
#include <set>

#ifdef OPCUA_ENABLED
#include <open62541/plugin/log.h>
#include <open62541/server.h>
#include <open62541/server_config_default.h>
#include <cstdarg>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#endif

namespace {

// Structural nodes have ids starting with '/', which no symbol name can
const QString kRoot = "/";
const QString kSimActive  = "/Simulation/Active";
const QString kSimRunning = "/Simulation/Running";
const QString kSimTime    = "/Simulation/Time";

QString folderOf(AutomationEngine::SymbolKind k) {
    switch (k) {
        case AutomationEngine::SymbolKind::Signal:   return "Signals";
        case AutomationEngine::SymbolKind::Actuator: return "Actuators";
        case AutomationEngine::SymbolKind::Sequence: return "Sequences";
        case AutomationEngine::SymbolKind::Flow:     return "PartFlow";
    }
    return {};
}

QString typeName(SignalType t) {
    switch (t) {
        case SignalType::Bool: return "Boolean";
        case SignalType::Int:  return "Int32";
        case SignalType::Real: return "Double";
    }
    return {};
}

QString csvField(QString s) { return '"' + s.replace('"', "\"\"") + '"'; }

} // namespace

// ── Address space (no server needed) ─────────────────────────────────────────

std::vector<OpcUaServer::Node> OpcUaServer::buildNodes(const SceneGraph& scene) {
    std::vector<Node> out;
    for (const auto& sym : AutomationEngine::buildSymbols(scene)) {
        Node n;
        n.nodeId = sym.name;
        n.type = sym.type;
        n.description = sym.help;
        const QString folder = folderOf(sym.kind);
        if (sym.kind == AutomationEngine::SymbolKind::Signal) {
            // A Position sensor's x … rz sit below the sensor's own node
            n.path = folder + "/" + QString(sym.name).replace('.', '/');
            const auto s = scene.allSignals().find(sym.ownerId);
            n.writable = s != scene.allSignals().end() && s->second.kind == SignalKind::Input && !sym.name.contains('.');
        } else {
            // <owner>.<field> → <Folder>/<owner>/<field>
            const int dot = sym.name.indexOf('.');
            n.path = folder + "/" + sym.name.left(dot) + "/" + sym.name.mid(dot + 1);
        }
        out.push_back(n);
    }
    out.push_back({kSimActive,  "Simulation/Active",  SignalType::Bool, false, "The simulation is active (from Play or Step until Reset)"});
    out.push_back({kSimRunning, "Simulation/Running", SignalType::Bool, false, "The simulation is playing (not paused)"});
    out.push_back({kSimTime,    "Simulation/Time",    SignalType::Real, false, "Simulation time (s)"});
    return out;
}

QString OpcUaServer::nodeListCsv(const SceneGraph& scene) {
    QStringList lines{"NodeId,BrowsePath,DataType,Access,Description"};
    for (const Node& n : buildNodes(scene))
        lines << QStringList{csvField("ns=1;s=" + n.nodeId), csvField("MotionStudio/" + n.path), typeName(n.type),
                             n.writable ? "ReadWrite" : "Read", csvField(n.description)}.join(',');
    return lines.join('\n') + '\n';
}

QString OpcUaServer::endpointUrl() const {
    const QString host = m_address == QHostAddress::Any || m_address == QHostAddress::AnyIPv4 ? QString("<this computer's address>")
                       : m_address == QHostAddress::LocalHost ? QString("localhost") : m_address.toString();
    return QString("opc.tcp://%1:%2").arg(host).arg(m_port);
}

// ── Values ───────────────────────────────────────────────────────────────────

double OpcUaServer::readNode(const QString& nodeId, SignalType* type, bool* ok) const {
    const auto it = m_vars.constFind(nodeId);
    if (it == m_vars.constEnd()) { *ok = false; return 0.0; }
    *ok = true;
    *type = it->type;
    AutomationEngine* a = m_sim->automation();
    if (nodeId == kSimActive)  return a->isActive() ? 1.0 : 0.0;
    if (nodeId == kSimRunning) return m_sim->isRunning() ? 1.0 : 0.0;
    if (nodeId == kSimTime)    return a->isActive() ? a->time() : 0.0;
    if (a->isActive()) {
        if (a->slotOf(nodeId) < 0) { *ok = false; return 0.0; }
        return it->writable ? a->displayValue(nodeId) : a->value(nodeId);
    }
    if (m_held.contains(nodeId)) return m_held.value(nodeId);
    for (auto& [id, s] : m_scene->allSignals())
        if (s.name == nodeId) return s.kind == SignalKind::Input || s.kind == SignalKind::Internal ? s.initialValue : 0.0;
    return 0.0;
}

bool OpcUaServer::writeNode(const QString& nodeId, double v) {
    const auto it = m_vars.constFind(nodeId);
    if (it == m_vars.constEnd() || !it->writable) return false;
    if (it->type == SignalType::Bool) v = v != 0.0 ? 1.0 : 0.0;
    m_held[nodeId] = v;
    AutomationEngine* a = m_sim->automation();
    if (a->isActive()) a->setInput(nodeId, v);
    return true;
}

void OpcUaServer::simulationCommand(const QString& name) {
    // Not from inside the server's callback: starting rebuilds nodes
    QTimer::singleShot(0, m_sim, [sim = m_sim, name] {
        if (name == "Play") sim->play();
        else if (name == "Pause") sim->pause();
        else if (name == "Reset") sim->reset();
    });
}

void OpcUaServer::applyHeld() {
    AutomationEngine* a = m_sim->automation();
    if (!a->isActive()) return;
    for (auto it = m_held.cbegin(); it != m_held.cend(); ++it)
        if (m_vars.contains(it.key())) a->setInput(it.key(), it.value());
}

void OpcUaServer::logged(int level, const QString& message) {
#ifdef OPCUA_ENABLED
    // Expected without encryption: anonymous access, no secure policy
    if (message.contains("AccessControl") || message.contains("SecurityPolicy")) return;
    if (level >= UA_LOGLEVEL_ERROR) m_startError = message;
    if (level >= UA_LOGLEVEL_WARNING) qWarning("OPC UA: %s", qPrintable(message));
#else
    Q_UNUSED(level) Q_UNUSED(message)
#endif
}

#ifdef OPCUA_ENABLED

// ── open62541 glue ───────────────────────────────────────────────────────────

namespace {

QString idOf(const UA_NodeId* id) {
    if (id->identifierType != UA_NODEIDTYPE_STRING) return {};
    return QString::fromUtf8(reinterpret_cast<const char*>(id->identifier.string.data), int(id->identifier.string.length));
}

UA_StatusCode readCallback(UA_Server*, const UA_NodeId*, void*, const UA_NodeId* nodeId, void* nodeContext,
                           UA_Boolean includeSourceTimeStamp, const UA_NumericRange* range, UA_DataValue* value) {
    if (range) return UA_STATUSCODE_BADINDEXRANGEINVALID;
    auto* self = static_cast<OpcUaServer*>(nodeContext);
    const QString id = idOf(nodeId);
    bool ok = false;
    SignalType t = SignalType::Real;
    const double v = self->readNode(id, &t, &ok);
    if (!ok) return UA_STATUSCODE_BADNODEIDUNKNOWN;
    UA_StatusCode rc = UA_STATUSCODE_GOOD;
    if (t == SignalType::Bool) {
        UA_Boolean b = v != 0.0;
        rc = UA_Variant_setScalarCopy(&value->value, &b, &UA_TYPES[UA_TYPES_BOOLEAN]);
    } else if (t == SignalType::Int) {
        UA_Int32 i = UA_Int32(std::clamp(std::round(v), -2147483648.0, 2147483647.0));
        rc = UA_Variant_setScalarCopy(&value->value, &i, &UA_TYPES[UA_TYPES_INT32]);
    } else {
        UA_Double d = v;
        rc = UA_Variant_setScalarCopy(&value->value, &d, &UA_TYPES[UA_TYPES_DOUBLE]);
    }
    if (rc != UA_STATUSCODE_GOOD) return rc;
    value->hasValue = true;
    if (includeSourceTimeStamp) {
        value->sourceTimestamp = UA_DateTime_now();
        value->hasSourceTimestamp = true;
    }
    return UA_STATUSCODE_GOOD;
}

bool numberOf(const UA_Variant& v, double* out) {
    if (!UA_Variant_isScalar(&v) || !v.data) return false;
    const UA_DataType* t = v.type;
    if (t == &UA_TYPES[UA_TYPES_BOOLEAN]) *out = *static_cast<UA_Boolean*>(v.data) ? 1.0 : 0.0;
    else if (t == &UA_TYPES[UA_TYPES_SBYTE])  *out = *static_cast<UA_SByte*>(v.data);
    else if (t == &UA_TYPES[UA_TYPES_BYTE])   *out = *static_cast<UA_Byte*>(v.data);
    else if (t == &UA_TYPES[UA_TYPES_INT16])  *out = *static_cast<UA_Int16*>(v.data);
    else if (t == &UA_TYPES[UA_TYPES_UINT16]) *out = *static_cast<UA_UInt16*>(v.data);
    else if (t == &UA_TYPES[UA_TYPES_INT32])  *out = *static_cast<UA_Int32*>(v.data);
    else if (t == &UA_TYPES[UA_TYPES_UINT32]) *out = *static_cast<UA_UInt32*>(v.data);
    else if (t == &UA_TYPES[UA_TYPES_INT64])  *out = double(*static_cast<UA_Int64*>(v.data));
    else if (t == &UA_TYPES[UA_TYPES_UINT64]) *out = double(*static_cast<UA_UInt64*>(v.data));
    else if (t == &UA_TYPES[UA_TYPES_FLOAT])  *out = *static_cast<UA_Float*>(v.data);
    else if (t == &UA_TYPES[UA_TYPES_DOUBLE]) *out = *static_cast<UA_Double*>(v.data);
    else return false;
    return std::isfinite(*out);
}

UA_StatusCode writeCallback(UA_Server*, const UA_NodeId*, void*, const UA_NodeId* nodeId, void* nodeContext,
                            const UA_NumericRange* range, const UA_DataValue* value) {
    if (range) return UA_STATUSCODE_BADINDEXRANGEINVALID;
    if (!value->hasValue) return UA_STATUSCODE_BADTYPEMISMATCH;
    double v = 0;
    if (!numberOf(value->value, &v)) return UA_STATUSCODE_BADTYPEMISMATCH;
    auto* self = static_cast<OpcUaServer*>(nodeContext);
    return self->writeNode(idOf(nodeId), v) ? UA_STATUSCODE_GOOD : UA_STATUSCODE_BADNOTWRITABLE;
}

UA_StatusCode methodCallback(UA_Server*, const UA_NodeId*, void*, const UA_NodeId* methodId, void* methodContext,
                             const UA_NodeId*, void*, size_t, const UA_Variant*, size_t, UA_Variant*) {
    const QString id = idOf(methodId);
    static_cast<OpcUaServer*>(methodContext)->simulationCommand(id.mid(id.lastIndexOf('/') + 1));
    return UA_STATUSCODE_GOOD;
}

void logCallback(void* context, UA_LogLevel level, UA_LogCategory, const char* msg, va_list args) {
    char buf[512];
    std::vsnprintf(buf, sizeof buf, msg, args);
    static_cast<OpcUaServer*>(context)->logged(int(level), QString::fromUtf8(buf));
}

void clearLogger(UA_Logger* logger) { std::free(logger); }

const UA_DataType* uaType(SignalType t) {
    switch (t) {
        case SignalType::Bool: return &UA_TYPES[UA_TYPES_BOOLEAN];
        case SignalType::Int:  return &UA_TYPES[UA_TYPES_INT32];
        case SignalType::Real: return &UA_TYPES[UA_TYPES_DOUBLE];
    }
    return &UA_TYPES[UA_TYPES_DOUBLE];
}

UA_NodeId stringId(UA_UInt16 ns, const QString& id) {
    return UA_NODEID_STRING_ALLOC(ns, id.toUtf8().constData());
}

} // namespace

bool OpcUaServer::available() { return true; }

OpcUaServer::OpcUaServer(SceneGraph* scene, SimulationEngine* sim, QObject* parent)
    : QObject(parent), m_scene(scene), m_sim(sim) {
    auto queueSync = [this] {
        if (!m_server || m_syncQueued) return;
        m_syncQueued = true;
        QTimer::singleShot(0, this, [this] { m_syncQueued = false; syncAddressSpace(); });
    };
    connect(m_scene, &SceneGraph::automationChanged, this, queueSync);
    connect(m_scene, &SceneGraph::motorAdded, this, queueSync);
    connect(m_scene, &SceneGraph::sceneCleared, this, queueSync);
    connect(m_sim, &SimulationEngine::activeChanged, this, [this](bool active) {
        if (!m_server) return;
        syncAddressSpace();
        if (active) applyHeld();
    });
}

// No signals while being destroyed: their receivers may already be gone
OpcUaServer::~OpcUaServer() { blockSignals(true); stop(); }

bool OpcUaServer::start(quint16 port, const QHostAddress& address) {
    stop();
    m_startError.clear();

    // open62541 listens with SO_REUSEPORT, so a second server on a taken port
    // would start and share it; a plain listener fails there (an exclusive
    // one on Windows, which also notices a server on another interface), so
    // try one first
    if (port != 0 && tcplisten::portHasListener(port)) {   // Windows: on any address
        m_error = QString("Port %1: The bound address is already in use").arg(port);
        return false;
    }
    {
        QTcpServer probe;
        QString why;
        if (!tcplisten::listen(&probe, address, port, &why)) {
            m_error = QString("Port %1: %2").arg(port).arg(why);
            return false;
        }
    }

    UA_ServerConfig config;
    std::memset(&config, 0, sizeof config);
    auto* logger = static_cast<UA_Logger*>(std::calloc(1, sizeof(UA_Logger)));
    logger->log = logCallback;
    logger->context = this;
    logger->clear = clearLogger;
    config.logging = logger;
    UA_StatusCode rc = UA_ServerConfig_setMinimal(&config, port, nullptr);
    if (rc != UA_STATUSCODE_GOOD) {
        m_error = QString("Can't configure the server: %1").arg(UA_StatusCode_name(rc));
        UA_ServerConfig_clean(&config);
        return false;
    }
    // Where to listen: an empty host listens on every interface
    const QString host = address == QHostAddress::Any || address == QHostAddress::AnyIPv4 ? QString()
                       : address == QHostAddress::LocalHost ? QString("localhost") : address.toString();
    UA_Array_delete(config.serverUrls, config.serverUrlsSize, &UA_TYPES[UA_TYPES_STRING]);
    config.serverUrls = static_cast<UA_String*>(UA_Array_new(1, &UA_TYPES[UA_TYPES_STRING]));
    config.serverUrlsSize = 1;
    config.serverUrls[0] = UA_STRING_ALLOC(QString("opc.tcp://%1:%2").arg(host).arg(port).toUtf8().constData());
    // Namespace 1 is the application URI's, so it is ours
    UA_String_clear(&config.applicationDescription.applicationUri);
    config.applicationDescription.applicationUri = UA_STRING_ALLOC(kNamespaceUri);
    UA_LocalizedText_clear(&config.applicationDescription.applicationName);
    config.applicationDescription.applicationName = UA_LOCALIZEDTEXT_ALLOC("en", "MotionStudio");
    UA_String_clear(&config.buildInfo.productName);
    config.buildInfo.productName = UA_STRING_ALLOC("MotionStudio");
    UA_String_clear(&config.buildInfo.manufacturerName);
    config.buildInfo.manufacturerName = UA_STRING_ALLOC("MotionStudio");
    UA_String_clear(&config.buildInfo.productUri);
    config.buildInfo.productUri = UA_STRING_ALLOC(kNamespaceUri);

    // Subscriptions as fast as the scan (16 ms), not open62541's 100 ms floor
    config.publishingIntervalLimits.min = 10.0;
    config.samplingIntervalLimits.min = 10.0;

    m_server = UA_Server_newWithConfig(&config);
    if (!m_server) {
        m_error = "Can't create the OPC UA server";
        return false;
    }
    m_ns = UA_Server_addNamespace(m_server, kNamespaceUri);
    rc = UA_Server_run_startup(m_server);
    // A port that is taken shows as a logged error, not always as a status
    if (rc != UA_STATUSCODE_GOOD || !m_startError.isEmpty()) {
        m_error = !m_startError.isEmpty() ? m_startError : QString(UA_StatusCode_name(rc));
        UA_Server_run_shutdown(m_server);
        UA_Server_delete(m_server);
        m_server = nullptr;
        return false;
    }
    m_port = port;
    m_address = address;
    m_error.clear();
    m_held.clear();
    m_sessions = 0;
    syncAddressSpace();
    // Simulation/Play, Pause, Reset: what the toolbar does, for clients
    // driving a headless server
    for (const char* name : {"Play", "Pause", "Reset"}) {
        UA_MethodAttributes attr = UA_MethodAttributes_default;
        attr.displayName = UA_LOCALIZEDTEXT_ALLOC("", name);
        attr.description = UA_LOCALIZEDTEXT_ALLOC("en", QString("%1 the simulation, as the toolbar button does").arg(name).toUtf8().constData());
        attr.executable = true;
        attr.userExecutable = true;
        UA_NodeId nid = stringId(m_ns, QString("/Simulation/") + name);
        UA_NodeId parent = stringId(m_ns, "/Simulation");
        UA_QualifiedName browse = UA_QUALIFIEDNAME_ALLOC(m_ns, name);
        UA_Server_addMethodNode(m_server, nid, parent, UA_NODEID_NUMERIC(0, UA_NS0ID_HASCOMPONENT), browse, attr,
                                methodCallback, 0, nullptr, 0, nullptr, this, nullptr);
        UA_MethodAttributes_clear(&attr);
        UA_QualifiedName_clear(&browse);
        UA_NodeId_clear(&parent);
        UA_NodeId_clear(&nid);
    }
    m_timer = new QTimer(this);
    m_timer->setTimerType(Qt::PreciseTimer);
    connect(m_timer, &QTimer::timeout, this, &OpcUaServer::iterate);
    m_timer->start(kIdleIterateMs);
    return true;
}

void OpcUaServer::stop() {
    if (!m_server) return;
    delete m_timer;
    m_timer = nullptr;
    UA_Server_run_shutdown(m_server);
    UA_Server_delete(m_server);
    m_server = nullptr;
    m_live.clear();
    m_vars.clear();
    m_held.clear();
    m_port = 0;
    if (m_sessions) { m_sessions = 0; emit sessionsChanged(0); }
}

int OpcUaServer::sessionCount() const { return m_sessions; }

void OpcUaServer::iterate() {
    if (!m_server) return;
    UA_Server_run_iterate(m_server, false);
    const int n = int(UA_Server_getStatistics(m_server).ss.currentSessionCount);
    if (n != m_sessions) {
        m_sessions = n;
        // Fast while a client is connected; without one, a slower poll keeps the app idle
        m_timer->setInterval(n > 0 ? kActiveIterateMs : kIdleIterateMs);
        emit sessionsChanged(n);
    }
}

void OpcUaServer::syncAddressSpace() {
    if (!m_server) return;
    // What the address space should hold: parents before children
    struct Want { QString id, parent, browse, description; bool variable = false, folder = false; SignalType type = SignalType::Real; bool writable = false; };
    std::vector<Want> want;
    std::set<QString> have;
    auto structural = [&](const QString& path, bool folder) {
        const QString id = "/" + path;
        if (have.count(id)) return;
        const int slash = path.lastIndexOf('/');
        want.push_back({id, slash < 0 ? kRoot : "/" + path.left(slash), path.mid(slash + 1), {}, false, folder});
        have.insert(id);
    };
    want.push_back({kRoot, {}, "MotionStudio", "The MotionStudio model", false, false});
    have.insert(kRoot);
    for (const char* f : {"Signals", "Actuators", "Sequences", "PartFlow", "Simulation"}) structural(f, true);
    const std::vector<Node> nodes = buildNodes(*m_scene);
    for (const Node& n : nodes) {
        const QStringList parts = n.path.split('/');
        QString parent;
        if (parts.size() == 3 && parts[0] == "Signals") parent = parts[1];             // a sensor field: below the sensor
        else if (parts.size() == 3) { structural(parts[0] + "/" + parts[1], false); parent = "/" + parts[0] + "/" + parts[1]; }
        else parent = "/" + parts[0];
        want.push_back({n.nodeId, parent, parts.last(), n.description, true, false, n.type, n.writable});
        have.insert(n.nodeId);
    }

    // Remove what is gone or changed (children first), keep the rest
    std::map<QString, QString> parentOf;
    for (const Want& w : want) parentOf[w.id] = w.parent;
    std::set<QString> drop;
    for (const auto& [id, live] : m_live) {
        auto it = std::find_if(want.begin(), want.end(), [&](const Want& w) { return w.id == id; });
        if (it == want.end() || it->variable != live.variable || it->type != live.type || it->writable != live.writable
            || it->parent != live.parent)
            drop.insert(id);
    }
    // A dropped node takes its live children with it
    for (bool grew = true; grew;) {
        grew = false;
        for (const auto& [id, live] : m_live)
            if (!drop.count(id) && drop.count(live.parent)) { drop.insert(id); grew = true; }
    }
    std::vector<QString> order(drop.begin(), drop.end());
    auto depth = [&](const QString& id) {
        int d = 0;
        for (QString p = m_live[id].parent; !p.isEmpty() && d < 64; p = m_live.count(p) ? m_live[p].parent : QString()) ++d;
        return d;
    };
    std::sort(order.begin(), order.end(), [&](const QString& a, const QString& b) { return depth(a) > depth(b); });
    for (const QString& id : order) {
        UA_NodeId nid = stringId(m_ns, id);
        UA_Server_deleteNode(m_server, nid, true);
        UA_NodeId_clear(&nid);
        m_live.erase(id);
    }

    // Add what is new. Adding a variable reads it once (to check its type),
    // so the lookup must know it first.
    m_vars.clear();
    for (const Node& n : nodes) m_vars.insert(n.nodeId, n);
    for (const Want& w : want) {
        if (m_live.count(w.id)) continue;
        UA_NodeId nid = stringId(m_ns, w.id);
        UA_NodeId parent = w.parent.isEmpty() ? UA_NODEID_NUMERIC(0, UA_NS0ID_OBJECTSFOLDER) : stringId(m_ns, w.parent);
        UA_QualifiedName browse = UA_QUALIFIEDNAME_ALLOC(m_ns, w.browse.toUtf8().constData());
        UA_StatusCode rc;
        if (w.variable) {
            UA_VariableAttributes attr = UA_VariableAttributes_default;
            attr.displayName = UA_LOCALIZEDTEXT_ALLOC("", w.browse.toUtf8().constData());
            attr.description = UA_LOCALIZEDTEXT_ALLOC("en", w.description.toUtf8().constData());
            attr.dataType = uaType(w.type)->typeId;
            attr.valueRank = UA_VALUERANK_SCALAR;
            attr.accessLevel = UA_ACCESSLEVELMASK_READ | (w.writable ? UA_ACCESSLEVELMASK_WRITE : 0);
            attr.userAccessLevel = attr.accessLevel;
            attr.minimumSamplingInterval = 16.0;   // one scan
            UA_DataSource ds;
            ds.read = readCallback;
            ds.write = writeCallback;
            rc = UA_Server_addDataSourceVariableNode(m_server, nid, parent, UA_NODEID_NUMERIC(0, UA_NS0ID_HASCOMPONENT), browse,
                                                     UA_NODEID_NUMERIC(0, UA_NS0ID_BASEDATAVARIABLETYPE), attr, ds, this, nullptr);
            UA_VariableAttributes_clear(&attr);
        } else {
            UA_ObjectAttributes attr = UA_ObjectAttributes_default;
            attr.displayName = UA_LOCALIZEDTEXT_ALLOC("", w.browse.toUtf8().constData());
            if (!w.description.isEmpty()) attr.description = UA_LOCALIZEDTEXT_ALLOC("en", w.description.toUtf8().constData());
            const bool top = w.parent.isEmpty() || w.folder;
            rc = UA_Server_addObjectNode(m_server, nid, parent,
                                         UA_NODEID_NUMERIC(0, top ? UA_NS0ID_ORGANIZES : UA_NS0ID_HASCOMPONENT), browse,
                                         UA_NODEID_NUMERIC(0, w.folder ? UA_NS0ID_FOLDERTYPE : UA_NS0ID_BASEOBJECTTYPE),
                                         attr, this, nullptr);
            UA_ObjectAttributes_clear(&attr);
        }
        UA_QualifiedName_clear(&browse);
        UA_NodeId_clear(&parent);
        UA_NodeId_clear(&nid);
        if (rc != UA_STATUSCODE_GOOD) {
            qWarning("OPC UA: can't add node %s: %s", qPrintable(w.id), UA_StatusCode_name(rc));
            continue;
        }
        m_live[w.id] = {w.variable, w.type, w.writable, w.parent};
    }
}

#else   // no open62541

bool OpcUaServer::available() { return false; }

OpcUaServer::OpcUaServer(SceneGraph* scene, SimulationEngine* sim, QObject* parent)
    : QObject(parent), m_scene(scene), m_sim(sim) {}
OpcUaServer::~OpcUaServer() = default;

bool OpcUaServer::start(quint16, const QHostAddress&) {
    m_error = "MotionStudio was built without OPC UA (open62541)";
    return false;
}
void OpcUaServer::stop() {}
int  OpcUaServer::sessionCount() const { return 0; }
void OpcUaServer::iterate() {}
void OpcUaServer::syncAddressSpace() {}

#endif
