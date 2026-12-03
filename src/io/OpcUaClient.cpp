#include "OpcUaClient.h"
#include <QThread>
#include <QTimer>
#include <functional>
#include <map>

#ifdef OPCUA_ENABLED
#include <open62541/client_config_default.h>
#include <open62541/client_highlevel.h>
#include <open62541/client_subscriptions.h>
#include <open62541/plugin/log.h>
#include <cmath>
#include <cstring>
#include <limits>

namespace {

QString qstr(const UA_String& s) {
    return QString::fromUtf8(reinterpret_cast<const char*>(s.data), int(s.length));
}

QString status(UA_StatusCode rc) { return QString::fromLatin1(UA_StatusCode_name(rc)); }

bool parseId(const QString& text, UA_NodeId* out) {
    const QByteArray utf8 = text.trimmed().toUtf8();
    UA_String s;
    s.length = size_t(utf8.size());
    s.data = reinterpret_cast<UA_Byte*>(const_cast<char*>(utf8.constData()));
    return UA_NodeId_parse(out, s) == UA_STATUSCODE_GOOD;
}

QString printId(const UA_NodeId& id) {
    UA_String s = UA_STRING_NULL;
    UA_NodeId_print(&id, &s);
    const QString out = qstr(s);
    UA_String_clear(&s);
    return out;
}

// A value as a QVariant: bool, qint64, quint64, double or text
QVariant toQVariant(const UA_Variant& v) {
    if (!v.type || !v.data) return {};
    if (!UA_Variant_isScalar(&v)) return QString("[%1 values]").arg(v.arrayLength);
    const UA_DataType* t = v.type;
    const void* d = v.data;
    if (t == &UA_TYPES[UA_TYPES_BOOLEAN]) return bool(*static_cast<const UA_Boolean*>(d));
    if (t == &UA_TYPES[UA_TYPES_SBYTE])   return qint64(*static_cast<const UA_SByte*>(d));
    if (t == &UA_TYPES[UA_TYPES_INT16])   return qint64(*static_cast<const UA_Int16*>(d));
    if (t == &UA_TYPES[UA_TYPES_INT32])   return qint64(*static_cast<const UA_Int32*>(d));
    if (t == &UA_TYPES[UA_TYPES_INT64])   return qint64(*static_cast<const UA_Int64*>(d));
    if (t == &UA_TYPES[UA_TYPES_BYTE])    return quint64(*static_cast<const UA_Byte*>(d));
    if (t == &UA_TYPES[UA_TYPES_UINT16])  return quint64(*static_cast<const UA_UInt16*>(d));
    if (t == &UA_TYPES[UA_TYPES_UINT32])  return quint64(*static_cast<const UA_UInt32*>(d));
    if (t == &UA_TYPES[UA_TYPES_UINT64])  return quint64(*static_cast<const UA_UInt64*>(d));
    if (t == &UA_TYPES[UA_TYPES_FLOAT])   return double(*static_cast<const UA_Float*>(d));
    if (t == &UA_TYPES[UA_TYPES_DOUBLE])  return *static_cast<const UA_Double*>(d);
    if (t == &UA_TYPES[UA_TYPES_STRING])  return qstr(*static_cast<const UA_String*>(d));
    if (t == &UA_TYPES[UA_TYPES_LOCALIZEDTEXT]) return qstr(static_cast<const UA_LocalizedText*>(d)->text);
    if (t == &UA_TYPES[UA_TYPES_DATETIME]) {
        const UA_DateTimeStruct s = UA_DateTime_toStruct(*static_cast<const UA_DateTime*>(d));
        return QString::asprintf("%04u-%02u-%02u %02u:%02u:%02u.%03u", s.year, s.month, s.day, s.hour, s.min, s.sec, s.milliSec);
    }
    return QString("(%1)").arg(QString::fromLatin1(t->typeName));
}

// `value` as an OPC UA scalar of the type named `type`
bool toUaVariant(const QVariant& value, const QString& type, UA_Variant* out, QString* error) {
    auto set = [&](const void* p, int index) { return UA_Variant_setScalarCopy(out, p, &UA_TYPES[index]) == UA_STATUSCODE_GOOD; };
    bool ok = true;
    auto integer = [&](double lo, double hi, int index, auto sample) -> bool {
        const double v = value.toDouble(&ok);
        if (!ok || std::isnan(v) || std::round(v) != v || v < lo || v > hi) {
            *error = QString("%1 needs a whole number from %2 to %3").arg(type).arg(lo, 0, 'f', 0).arg(hi, 0, 'f', 0);
            return false;
        }
        decltype(sample) x = decltype(sample)(v);
        return set(&x, index);
    };
    if (type == "Boolean") {
        UA_Boolean b = value.typeId() == QMetaType::QString
                           ? QStringList{"1", "true", "on", "yes"}.contains(value.toString().trimmed().toLower())
                           : value.toBool();
        return set(&b, UA_TYPES_BOOLEAN);
    }
    if (type == "SByte")  return integer(-128, 127, UA_TYPES_SBYTE, UA_SByte{});
    if (type == "Byte")   return integer(0, 255, UA_TYPES_BYTE, UA_Byte{});
    if (type == "Int16")  return integer(-32768, 32767, UA_TYPES_INT16, UA_Int16{});
    if (type == "UInt16") return integer(0, 65535, UA_TYPES_UINT16, UA_UInt16{});
    if (type == "Int32")  return integer(-2147483648.0, 2147483647.0, UA_TYPES_INT32, UA_Int32{});
    if (type == "UInt32") return integer(0, 4294967295.0, UA_TYPES_UINT32, UA_UInt32{});
    if (type == "Int64")  return integer(-9.2e18, 9.2e18, UA_TYPES_INT64, UA_Int64{});
    if (type == "UInt64") return integer(0, 1.8e19, UA_TYPES_UINT64, UA_UInt64{});
    if (type == "Float" || type == "Double") {
        const double v = value.toDouble(&ok);
        if (!ok || !std::isfinite(v)) { *error = "Not a number"; return false; }
        if (type == "Float") { UA_Float f = UA_Float(v); return set(&f, UA_TYPES_FLOAT); }
        UA_Double x = v;
        return set(&x, UA_TYPES_DOUBLE);
    }
    if (type == "String") {
        UA_String s = UA_STRING_ALLOC(value.toString().toUtf8().constData());
        const bool r = set(&s, UA_TYPES_STRING);
        UA_String_clear(&s);
        return r;
    }
    *error = QString("Can't write a %1").arg(type.isEmpty() ? QString("value of unknown type") : type);
    return false;
}

void silentLog(void*, UA_LogLevel, UA_LogCategory, const char*, va_list) {}
void freeLogger(UA_Logger* l) { std::free(l); }

} // namespace

// The connection; lives on its own thread
class OpcUaClientWorker : public QObject {
public:
    explicit OpcUaClientWorker(OpcUaClient* facade) : m_facade(facade) {}
    ~OpcUaClientWorker() override { drop({}); }

    // Runs `f` on the facade's (main) thread
    void post(std::function<void()> f) { QMetaObject::invokeMethod(m_facade, std::move(f), Qt::QueuedConnection); }

    void connectTo(const QString& url) {
        drop({});
        UA_ClientConfig cfg;
        std::memset(&cfg, 0, sizeof cfg);
        auto* logger = static_cast<UA_Logger*>(std::calloc(1, sizeof(UA_Logger)));
        logger->log = silentLog;
        logger->clear = freeLogger;
        cfg.logging = logger;
        UA_ClientConfig_setDefault(&cfg);
        cfg.timeout = 4000;
        // Read the server's state every second: a connection the server reset
        // (or a dead network) is only noticed when the client sends something
        cfg.connectivityCheckInterval = 1000;
        cfg.clientContext = this;
        cfg.inactivityCallback = [](UA_Client* c) {
            static_cast<OpcUaClientWorker*>(UA_Client_getContext(c))->m_noAnswer = true;
        };
        m_noAnswer = false;
        m_client = UA_Client_newWithConfig(&cfg);
        const UA_StatusCode rc = m_client ? UA_Client_connect(m_client, url.toUtf8().constData()) : UA_STATUSCODE_BADOUTOFMEMORY;
        if (rc != UA_STATUSCODE_GOOD) {
            if (m_client) UA_Client_delete(m_client);
            m_client = nullptr;
            const QString why = rc == UA_STATUSCODE_BADCONNECTIONREJECTED || rc == UA_STATUSCODE_BADCONNECTIONCLOSED
                                        || rc == UA_STATUSCODE_BADCOMMUNICATIONERROR
                                        || rc == UA_STATUSCODE_BADDISCONNECT || rc == UA_STATUSCODE_BADTIMEOUT
                                    ? QString("Nothing answers at %1 (%2). Is the server running?").arg(url, status(rc))
                                    : QString("Can't connect to %1: %2").arg(url, status(rc));
            post([f = m_facade, why] { f->m_connected = false; emit f->connectionChanged(false, why); });
            return;
        }
        UA_UInt16 ns = 0;
        UA_String uri = UA_STRING(const_cast<char*>("urn:motionstudio"));
        const int msNs = UA_Client_NamespaceGetIndex(m_client, &uri, &ns) == UA_STATUSCODE_GOOD ? int(ns) : -1;
        UA_CreateSubscriptionRequest req = UA_CreateSubscriptionRequest_default();
        req.requestedPublishingInterval = 20.0;
        const UA_CreateSubscriptionResponse sub = UA_Client_Subscriptions_create(m_client, req, this, nullptr, nullptr);
        m_subId = sub.responseHeader.serviceResult == UA_STATUSCODE_GOOD ? sub.subscriptionId : 0;
        if (!m_timer) {
            m_timer = new QTimer(this);
            m_timer->setTimerType(Qt::PreciseTimer);   // coarse lands on 15.6 ms on Windows
            connect(m_timer, &QTimer::timeout, this, [this] { iterate(); });
        }
        m_timer->start(10);
        post([f = m_facade, url, msNs] {
            f->m_connected = true;
            f->m_msNamespace = msNs;
            emit f->connectionChanged(true, QString("Connected to %1").arg(url));
        });
    }

    // Closes the connection; `why` non-empty reports it
    void drop(const QString& why) {
        if (m_timer) m_timer->stop();
        if (!m_client) return;
        UA_Client_disconnect(m_client);
        UA_Client_delete(m_client);
        m_client = nullptr;
        m_subId = 0;
        m_monToNode.clear();
        m_nodeToMon.clear();
        post([f = m_facade, why] {
            f->m_connected = false;
            f->m_msNamespace = -1;
            emit f->connectionChanged(false, why.isEmpty() ? QString("Disconnected") : why);
        });
    }

    void iterate() {
        if (!m_client) return;
        UA_Client_run_iterate(m_client, 0);
        UA_SecureChannelState channel;
        UA_SessionState session;
        UA_StatusCode connect = UA_STATUSCODE_GOOD;
        UA_Client_getState(m_client, &channel, &session, &connect);
        if (m_noAnswer)
            drop(QString("Connection lost (%1)").arg(status(UA_STATUSCODE_BADTIMEOUT)));
        else if (session != UA_SESSIONSTATE_ACTIVATED || connect != UA_STATUSCODE_GOOD)
            drop(QString("Connection lost (%1)").arg(status(connect != UA_STATUSCODE_GOOD ? connect : UA_STATUSCODE_BADSESSIONCLOSED)));
    }

    void browse(const QString& parentText) {
        QList<OpcUaClient::BrowseItem> items;
        QString error;
        UA_NodeId parent;
        if (!m_client) error = "Not connected";
        else if (!parseId(parentText, &parent)) error = "Not a node id: " + parentText;
        else {
            UA_BrowseRequest req;
            UA_BrowseRequest_init(&req);
            req.requestedMaxReferencesPerNode = 0;
            req.nodesToBrowse = UA_BrowseDescription_new();
            req.nodesToBrowseSize = 1;
            req.nodesToBrowse[0].nodeId = parent;   // owned by the request now
            req.nodesToBrowse[0].browseDirection = UA_BROWSEDIRECTION_FORWARD;
            req.nodesToBrowse[0].referenceTypeId = UA_NODEID_NUMERIC(0, UA_NS0ID_HIERARCHICALREFERENCES);
            req.nodesToBrowse[0].includeSubtypes = true;
            req.nodesToBrowse[0].resultMask = UA_BROWSERESULTMASK_ALL;
            UA_BrowseResponse resp = UA_Client_Service_browse(m_client, req);
            UA_ByteString cont = UA_BYTESTRING_NULL;
            auto collect = [&](const UA_BrowseResult& r) {
                for (size_t j = 0; j < r.referencesSize; ++j) {
                    const UA_ReferenceDescription& ref = r.references[j];
                    OpcUaClient::BrowseItem it;
                    it.nodeId = printId(ref.nodeId.nodeId);
                    it.name = qstr(ref.displayName.text);
                    if (it.name.isEmpty()) it.name = qstr(ref.browseName.name);
                    it.kind = ref.nodeClass == UA_NODECLASS_OBJECT ? OpcUaClient::NodeKind::Object
                            : ref.nodeClass == UA_NODECLASS_VARIABLE ? OpcUaClient::NodeKind::Variable
                            : ref.nodeClass == UA_NODECLASS_METHOD ? OpcUaClient::NodeKind::Method
                                                                   : OpcUaClient::NodeKind::Other;
                    items << it;
                }
                UA_ByteString_clear(&cont);
                UA_ByteString_copy(&r.continuationPoint, &cont);
            };
            if (resp.responseHeader.serviceResult != UA_STATUSCODE_GOOD) error = status(resp.responseHeader.serviceResult);
            else if (resp.resultsSize && resp.results[0].statusCode != UA_STATUSCODE_GOOD) error = status(resp.results[0].statusCode);
            else if (resp.resultsSize) collect(resp.results[0]);
            UA_BrowseResponse_clear(&resp);
            for (int guard = 0; cont.length && guard < 100; ++guard) {   // large folders come in parts
                UA_BrowseNextRequest next;
                UA_BrowseNextRequest_init(&next);
                next.continuationPoints = &cont;
                next.continuationPointsSize = 1;
                UA_BrowseNextResponse nr = UA_Client_Service_browseNext(m_client, next);
                UA_ByteString_clear(&cont);
                if (nr.resultsSize && nr.results[0].statusCode == UA_STATUSCODE_GOOD) collect(nr.results[0]);
                UA_BrowseNextResponse_clear(&nr);
            }
            UA_ByteString_clear(&cont);
            UA_BrowseRequest_clear(&req);
        }
        post([f = m_facade, parentText, items, error] { emit f->browsed(parentText, items, error); });
    }

    static void onDataChange(UA_Client*, UA_UInt32, void* subContext, UA_UInt32 monId, void*, UA_DataValue* value) {
        auto* self = static_cast<OpcUaClientWorker*>(subContext);
        const auto it = self->m_monToNode.find(monId);
        if (it == self->m_monToNode.end()) return;
        const QString id = it->second;
        const QVariant v = value->hasValue ? toQVariant(value->value) : QVariant();
        const QString type = value->hasValue && value->value.type ? QString::fromLatin1(value->value.type->typeName) : QString();
        const QString st = value->hasStatus && value->status != UA_STATUSCODE_GOOD ? status(value->status) : QString();
        self->post([f = self->m_facade, id, v, type, st] { emit f->valueChanged(id, v, type, st); });
    }

    void watch(const QString& idText) {
        QString error, name = idText;
        bool writable = false;
        UA_NodeId id;
        if (!m_client || !m_subId) error = "Not connected";
        else if (!parseId(idText, &id)) error = "Not a node id: " + idText;
        else if (m_nodeToMon.count(idText)) return;
        else {
            UA_NodeClass nc = UA_NODECLASS_UNSPECIFIED;
            UA_StatusCode rc = UA_Client_readNodeClassAttribute(m_client, id, &nc);
            if (rc != UA_STATUSCODE_GOOD) error = status(rc);
            else if (nc != UA_NODECLASS_VARIABLE) error = "Not a variable";
            else {
                UA_LocalizedText dn;
                if (UA_Client_readDisplayNameAttribute(m_client, id, &dn) == UA_STATUSCODE_GOOD) {
                    if (dn.text.length) name = qstr(dn.text);
                    UA_LocalizedText_clear(&dn);
                }
                UA_Byte access = 0;
                if (UA_Client_readUserAccessLevelAttribute(m_client, id, &access) == UA_STATUSCODE_GOOD)
                    writable = access & UA_ACCESSLEVELMASK_WRITE;
                UA_MonitoredItemCreateRequest item = UA_MonitoredItemCreateRequest_default(id);
                item.requestedParameters.samplingInterval = 20.0;
                UA_MonitoredItemCreateResult r = UA_Client_MonitoredItems_createDataChange(
                    m_client, m_subId, UA_TIMESTAMPSTORETURN_SOURCE, item, nullptr, onDataChange, nullptr);
                if (r.statusCode != UA_STATUSCODE_GOOD) error = status(r.statusCode);
                else {
                    m_monToNode[r.monitoredItemId] = idText;
                    m_nodeToMon[idText] = r.monitoredItemId;
                }
                UA_MonitoredItemCreateResult_clear(&r);
                UA_MonitoredItemCreateRequest_clear(&item);
                id = UA_NODEID_NULL;   // owned and freed by the request
            }
            UA_NodeId_clear(&id);
        }
        post([f = m_facade, idText, name, writable, error] { emit f->watched(idText, name, writable, error); });
    }

    void unwatch(const QString& idText) {
        const auto it = m_nodeToMon.find(idText);
        if (it == m_nodeToMon.end()) return;
        if (m_client) UA_Client_MonitoredItems_deleteSingle(m_client, m_subId, it->second);
        m_monToNode.erase(it->second);
        m_nodeToMon.erase(it);
    }

    void write(const QString& idText, const QVariant& value, const QString& type) {
        QString error;
        UA_NodeId id;
        UA_Variant v;
        UA_Variant_init(&v);
        if (!m_client) error = "Not connected";
        else if (!parseId(idText, &id)) error = "Not a node id: " + idText;
        else {
            if (toUaVariant(value, type, &v, &error)) {
                const UA_StatusCode rc = UA_Client_writeValueAttribute(m_client, id, &v);
                if (rc != UA_STATUSCODE_GOOD) error = status(rc);
            }
            UA_NodeId_clear(&id);
        }
        UA_Variant_clear(&v);
        post([f = m_facade, idText, error] { emit f->written(idText, error); });
    }

    void call(const QString& objectText, const QString& methodText) {
        QString error;
        UA_NodeId obj, method;
        if (!m_client) error = "Not connected";
        else if (!parseId(objectText, &obj) || !parseId(methodText, &method)) error = "Not a node id";
        else {
            size_t outSize = 0;
            UA_Variant* out = nullptr;
            const UA_StatusCode rc = UA_Client_call(m_client, obj, method, 0, nullptr, &outSize, &out);
            if (rc != UA_STATUSCODE_GOOD) error = status(rc);
            UA_Array_delete(out, outSize, &UA_TYPES[UA_TYPES_VARIANT]);
            UA_NodeId_clear(&obj);
            UA_NodeId_clear(&method);
        }
        post([f = m_facade, methodText, error] { emit f->called(methodText, error); });
    }

private:
    OpcUaClient* m_facade;
    UA_Client*   m_client = nullptr;
    QTimer*      m_timer = nullptr;
    UA_UInt32    m_subId = 0;
    bool         m_noAnswer = false;   // the connectivity check timed out
    std::map<UA_UInt32, QString> m_monToNode;
    std::map<QString, UA_UInt32> m_nodeToMon;
};

bool OpcUaClient::available() { return true; }

OpcUaClient::OpcUaClient(QObject* parent) : QObject(parent) {
    m_thread = new QThread(this);
    m_thread->setObjectName("OPC UA client");
    m_worker = new OpcUaClientWorker(this);
    m_worker->moveToThread(m_thread);
    m_thread->start();
}

OpcUaClient::~OpcUaClient() {
    // Close on the worker's thread, then stop it
    QMetaObject::invokeMethod(m_worker, [w = m_worker] { w->drop({}); }, Qt::BlockingQueuedConnection);
    m_thread->quit();
    m_thread->wait();
    delete m_worker;
}

void OpcUaClient::connectTo(const QString& url) {
    m_url = url.trimmed();
    QMetaObject::invokeMethod(m_worker, [w = m_worker, u = m_url] { w->connectTo(u); }, Qt::QueuedConnection);
}
void OpcUaClient::disconnectFromServer() {
    QMetaObject::invokeMethod(m_worker, [w = m_worker] { w->drop({}); }, Qt::QueuedConnection);
}
void OpcUaClient::browse(const QString& nodeId) {
    QMetaObject::invokeMethod(m_worker, [w = m_worker, nodeId] { w->browse(nodeId); }, Qt::QueuedConnection);
}
void OpcUaClient::watch(const QString& nodeId) {
    QMetaObject::invokeMethod(m_worker, [w = m_worker, nodeId] { w->watch(nodeId); }, Qt::QueuedConnection);
}
void OpcUaClient::unwatch(const QString& nodeId) {
    QMetaObject::invokeMethod(m_worker, [w = m_worker, nodeId] { w->unwatch(nodeId); }, Qt::QueuedConnection);
}
void OpcUaClient::write(const QString& nodeId, const QVariant& value, const QString& type) {
    QMetaObject::invokeMethod(m_worker, [w = m_worker, nodeId, value, type] { w->write(nodeId, value, type); }, Qt::QueuedConnection);
}
void OpcUaClient::call(const QString& objectId, const QString& methodId) {
    QMetaObject::invokeMethod(m_worker, [w = m_worker, objectId, methodId] { w->call(objectId, methodId); }, Qt::QueuedConnection);
}

#else   // no open62541

class OpcUaClientWorker {};

bool OpcUaClient::available() { return false; }
OpcUaClient::OpcUaClient(QObject* parent) : QObject(parent) {}
OpcUaClient::~OpcUaClient() = default;
void OpcUaClient::connectTo(const QString& url) {
    m_url = url;
    QMetaObject::invokeMethod(this, [this] {
        emit connectionChanged(false, "MotionStudio was built without OPC UA (open62541)");
    }, Qt::QueuedConnection);
}
void OpcUaClient::disconnectFromServer() {}
void OpcUaClient::browse(const QString&) {}
void OpcUaClient::watch(const QString&) {}
void OpcUaClient::unwatch(const QString&) {}
void OpcUaClient::write(const QString&, const QVariant&, const QString&) {}
void OpcUaClient::call(const QString&, const QString&) {}

#endif
