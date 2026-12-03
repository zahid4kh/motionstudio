#pragma once
#include <QHostAddress>
#include <QJsonObject>
#include <QJsonValue>
#include <QObject>
#include <QHash>
#include <QVariant>
#include <QStringList>
#include <functional>
#include <map>
#include <vector>
#include "../automation/AutomationEngine.h"
#include "../automation/Take.h"
#include "../scene/Mate.h"
#include <memory>

class QTcpServer;
class QTcpSocket;
class SceneGraph;
class SimulationEngine;

// The robot API: lets programs (the Python, C++ and Kotlin libraries in
// api/) drive the model over TCP. One JSON object per line each way:
//
//   → {"id": 7, "method": "tool.moveL", "params": {"robot": "Robot", "target": {"z": 100}}}
//   ← {"id": 7, "result": {"motion": 3, "state": "done"}}
//   ← {"id": 7, "error": {"code": "out_of_reach", "message": "the target is out of reach (12.0 mm off)"}}
//
// Lengths are millimetres, angles degrees, speeds per second; rotations are
// Euler XYZ like object transforms. Robots are found by the names of their
// root objects, tools and frames by object name or path ("Cell/Robot/TCP"),
// joints by their actuators' names. A motion with "wait" (the default) is
// answered when it ends; requests from one client are answered in any order,
// so a client matches replies by id. api/PROTOCOL.md lists every method.
//
// Commands that need the simulation (moves, signal writes, waits) start it
// when it is not running.
class ApiServer : public QObject {
    Q_OBJECT
public:
    static constexpr quint16 kDefaultPort = 5800;
    static constexpr int     kProtocol    = 1;

    ApiServer(SceneGraph* scene, SimulationEngine* sim, QObject* parent = nullptr);
    ~ApiServer() override;

    bool    start(quint16 port = kDefaultPort, const QHostAddress& address = QHostAddress::LocalHost);
    void    stop();
    bool    isListening() const;
    quint16 port() const;
    int     clientCount() const { return int(m_peers.size()); }
    QString lastError() const { return m_error; }
    long    requestCount() const { return m_requests; }
    // The project file the scene was opened from or saved to ("" = none):
    // what scene.save writes when it is given no path
    void    setProjectPath(const QString& path) { m_projectPath = path; }
    QString projectPath() const { return m_projectPath; }
    // Whether the open project has unsaved changes (the app's flag): then
    // scene.new and scene.open need "discard": true
    void    setUnsavedCheck(std::function<bool()> check) { m_unsaved = std::move(check); }

    // A mechanism as the API sees it: a root object and the actuated joints
    // below it that form one machine (a robot arm, a humanoid, a turntable)
    struct Robot {
        int              root = -1;
        QString          name, path;
        std::vector<int> joints;   // actuated, in actuator order
        std::vector<int> tools;    // objects named …TCP…, else the end of the longest chain
    };
    static std::vector<Robot> findRobots(const SceneGraph& scene);
    static QString pathOf(const SceneGraph& scene, int id);

    // ── Clients without a socket (the MCP endpoint in the app, tests) ──
    // A peer is one client: replies to its requests go to `send` (in any
    // order, matched by id). Its takes and pending answers end with it.
    using Sender = std::function<void(const QJsonObject&)>;
    int  openPeer(Sender send, const QString& client = {});
    void closePeer(int peer);
    // Handles one request {"id", "method", "params"} from a peer
    void dispatch(int peer, const QJsonObject& request);
    // Sends a reply ({"result"} or {"error"}) for request `id` to a peer, if still there
    void answerLater(int peer, const QJsonValue& id, const QJsonObject& reply);

    // ── Methods added by the app (view, undo …) ──
    // An answer that waits for the simulation (a motion, a time, a condition)
    struct Pending {
        int              peer = 0;
        QJsonValue       id;
        enum class Kind { Motion, Time, Condition } kind = Kind::Motion;
        int              motion = -1;
        double           until = 0;      // Time: simulation time to answer at
        double           timeoutAt = -1; // simulation time, -1 = none
        expr::Expression condition;
        QString          conditionText;
    };
    // What a method gets: the peer, the request's id, and ways to answer later
    struct Call {
        int         peer = 0;
        QJsonValue  id;
        bool        deferred = false;   // answered later from checkPending (`pending`)
        bool        async    = false;   // answered later by the method itself (answerLater)
        Pending     pending;
    };
    using Handler = std::function<QJsonValue(ApiServer*, const QJsonObject&, Call&)>;
    // Adds or replaces a method. Methods listed in appMethods() that no one
    // registered answer with the error not_available (motionstudio-server).
    void registerMethod(const QString& name, Handler handler);
    static const QStringList& appMethods();
    QStringList methods() const;   // every method this server answers, sorted
    void setAppWindow(bool app) { m_app = app; }
    // The app's Modbus and OPC UA servers; without them the API makes its own
    void setModbus(class ModbusServer* modbus);
    void setOpcUa(class OpcUaServer* opcua);
    bool isApp() const { return m_app; }
    // Throws the API error {code, message} from a method handler
    [[noreturn]] static void raise(const QString& code, const QString& message);

signals:
    void clientsChanged(int count);
    void activity();
    // After each request: the client's name (from hello), the method, and
    // "ok", "later" (answered when done) or the error code
    void requestHandled(const QString& client, const QString& method, const QString& outcome);
    // A program asks the app to show a note (app.message)
    void statusMessage(const QString& text);
    // A Modbus or OPC UA server was started or stopped through the API
    void ioChanged();
    // A program replaced the whole scene (scene.new, scene.open) or saved it
    void projectReplaced(const QString& path);
    void projectSaved(const QString& path);
    // A program imported a model (scene.import); its top object
    void imported(int rootId);

private:
    void onNewConnection();
    void onReadyRead(QTcpSocket* socket);
    void onDisconnected(QTcpSocket* socket);
    void handleLine(int peer, const QByteArray& line);
    void send(int peer, const QJsonObject& msg);
    void checkPending();
    static const std::map<QString, Handler>& handlers();

    // Method helpers (throw ApiError)
    void   ensureRunning();
    Robot  robotParam(const QJsonObject& p, bool required = true) const;
    int    objectParam(const QString& what, const QString& name, int within = -1) const;
    int    toolParam(const QJsonObject& p, const Robot& r) const;
    int    jointByName(const QString& name, const Robot* r) const;
    QJsonObject poseOf(int objectId, int frameId) const;
    QJsonObject motionReply(int id) const;
    QJsonValue  submit(const QJsonObject& p, Call& call, const AutomationEngine::MotionRequest& req);

    // Methods
    QJsonValue hello(const QJsonObject& p, Call& c);
    QJsonValue appCapabilities(const QJsonObject& p, Call& c);
    QJsonValue appMessage(const QJsonObject& p, Call& c);
    QJsonValue simState(const QJsonObject& p, Call& c);
    QJsonValue simPlay(const QJsonObject& p, Call& c);
    QJsonValue simPause(const QJsonObject& p, Call& c);
    QJsonValue simReset(const QJsonObject& p, Call& c);
    QJsonValue simSpeed(const QJsonObject& p, Call& c);
    QJsonValue simWait(const QJsonObject& p, Call& c);
    QJsonValue sceneRobots(const QJsonObject& p, Call& c);
    QJsonValue robotInfo(const QJsonObject& p, Call& c);
    QJsonValue robotJoints(const QJsonObject& p, Call& c);
    QJsonValue robotMoveJoints(const QJsonObject& p, Call& c);
    QJsonValue robotMoveToPose(const QJsonObject& p, Call& c);
    QJsonValue robotHome(const QJsonObject& p, Call& c);
    QJsonValue robotStop(const QJsonObject& p, Call& c);
    QJsonValue toolPose(const QJsonObject& p, Call& c);
    QJsonValue toolMove(const QJsonObject& p, Call& c, bool linear);
    QJsonValue motionStatus(const QJsonObject& p, Call& c);
    QJsonValue motionWait(const QJsonObject& p, Call& c);
    QJsonValue motionCancel(const QJsonObject& p, Call& c);
    QJsonValue actuatorGet(const QJsonObject& p, Call& c);
    QJsonValue actuatorRun(const QJsonObject& p, Call& c);
    QJsonValue signalList(const QJsonObject& p, Call& c);
    QJsonValue signalGet(const QJsonObject& p, Call& c);
    QJsonValue signalSet(const QJsonObject& p, Call& c);
    QJsonValue signalWaitUntil(const QJsonObject& p, Call& c);
    QJsonValue humanoidWalk(const QJsonObject& p, Call& c);
    QJsonValue humanoidWalkTo(const QJsonObject& p, Call& c);
    QJsonValue humanoidWalkPath(const QJsonObject& p, Call& c);
    QJsonValue humanoidSteps(const QJsonObject& p, Call& c);
    QJsonValue humanoidStop(const QJsonObject& p, Call& c);
    QJsonValue humanoidState(const QJsonObject& p, Call& c);
    QJsonValue robotPlay(const QJsonObject& p, Call& c);
    QJsonValue takeStart(const QJsonObject& p, Call& c);
    QJsonValue takeStop(const QJsonObject& p, Call& c);
    QJsonValue takeStatus(const QJsonObject& p, Call& c);
    void       sampleTakes();

    // Building scenes (ApiScene.cpp)
    void        requireEditable() const;
    QMatrix4x4  frameParam(const QJsonObject& p, const QString& key, int parentId, const QString& fallback) const;
    QJsonObject objectInfo(int id) const;
    QJsonObject jointInfo(int jointId, const QMatrix4x4& frame) const;
    int         jointParam(const QJsonObject& p, const QString& key) const;
    int         objectOrNull(const QJsonObject& p, const QString& key) const;
    void        applyObject(int id, const QJsonObject& p, bool creating);
    void        applyJoint(int jointId, const QJsonObject& p, bool creating);
    void        readSensor(SensorConfig& s, const QJsonObject& p, bool zoneOnly);
    QJsonObject sensorJson(const SensorConfig& s) const;
    Operation   readOperation(const QJsonObject& o, const std::vector<Operation>& before);
    QJsonObject operationJson(const Operation& op, const Sequence& seq) const;
    QJsonValue  sceneNew(const QJsonObject& p, Call& c);
    QJsonValue  sceneOpen(const QJsonObject& p, Call& c);
    QJsonValue  sceneSave(const QJsonObject& p, Call& c);
    QJsonValue  sceneInfo(const QJsonObject& p, Call& c);
    QJsonValue  sceneCheck(const QJsonObject& p, Call& c);
    QJsonValue  sceneObjects(const QJsonObject& p, Call& c);
    QJsonValue  sceneImport(const QJsonObject& p, Call& c);
    QJsonValue  objectAdd(const QJsonObject& p, Call& c);
    QJsonValue  objectGet(const QJsonObject& p, Call& c);
    QJsonValue  objectSet(const QJsonObject& p, Call& c);
    QJsonValue  objectRemove(const QJsonObject& p, Call& c);
    QJsonValue  objectGroup(const QJsonObject& p, Call& c);
    QJsonValue  objectDuplicate(const QJsonObject& p, Call& c);
    QJsonValue  objectBounds(const QJsonObject& p, Call& c);
    QJsonValue  objectFeatures(const QJsonObject& p, Call& c);
    QJsonValue  jointAdd(const QJsonObject& p, Call& c);
    QJsonValue  jointGet(const QJsonObject& p, Call& c);
    QJsonValue  jointSet(const QJsonObject& p, Call& c);
    QJsonValue  jointRemove(const QJsonObject& p, Call& c);
    QJsonValue  bodySet(const QJsonObject& p, Call& c);
    QJsonValue  beltSet(const QJsonObject& p, Call& c);
    QJsonValue  signalAdd(const QJsonObject& p, Call& c);
    QJsonValue  sensorAdd(const QJsonObject& p, Call& c);
    QJsonValue  poseAdd(const QJsonObject& p, Call& c);
    QJsonValue  sequenceAdd(const QJsonObject& p, Call& c);
    QJsonValue  sequenceGet(const QJsonObject& p, Call& c);
    QJsonValue  sourceAdd(const QJsonObject& p, Call& c);
    QJsonValue  sinkAdd(const QJsonObject& p, Call& c);
    QJsonValue  automationRemove(const QJsonObject& p, Call& c);
    // Read side (ApiAutomation.cpp)
    QJsonObject signalJson(const Signal& s) const;
    QJsonObject poseInfo(const Pose& p) const;
    QJsonObject sourceInfo(const PartSource& s) const;
    QJsonObject sinkInfo(const PartSink& s) const;
    QJsonObject motionInfo(int id) const;
    QJsonObject sequenceInfo(const Sequence& q) const;
    QJsonValue  automationList(const QJsonObject& p, Call& c);
    QJsonValue  automationGet(const QJsonObject& p, Call& c);
    QJsonValue  exprCheck(const QJsonObject& p, Call& c);
    QJsonValue  exprSymbols(const QJsonObject& p, Call& c);
    QJsonValue  exprFunctions(const QJsonObject& p, Call& c);
    QJsonValue  exprEval(const QJsonObject& p, Call& c);
    QJsonValue  sequenceStatus(const QJsonObject& p, Call& c);
    QJsonValue  runtimeStatus(const QJsonObject& p, Call& c);
    QJsonValue  sensorRead(const QJsonObject& p, Call& c);
    QJsonValue  simStep(const QJsonObject& p, Call& c);
    QJsonValue  timelineInfo(const QJsonObject& p, Call& c);
    QJsonValue  timelineSeek(const QJsonObject& p, Call& c);
    QJsonValue  timelineValues(const QJsonObject& p, Call& c);
    QJsonValue  interferenceEnable(const QJsonObject& p, Call& c);
    QJsonValue  interferenceEvents(const QJsonObject& p, Call& c);
    QJsonValue  templateList(const QJsonObject& p, Call& c);
    QJsonValue  componentList(const QJsonObject& p, Call& c);
    QJsonValue  helpTopics(const QJsonObject& p, Call& c);
    QJsonValue  helpGet(const QJsonObject& p, Call& c);
    // Edit side (ApiEdit.cpp)
    MateFeature featureParam(const QJsonObject& p, const QString& key);
    QJsonObject mateJson(const Mate& m) const;
    int         mateParam(const QJsonObject& p) const;
    QJsonValue  signalDefine(const QJsonObject& p, Call& c);
    QJsonValue  sensorSet(const QJsonObject& p, Call& c);
    QJsonValue  sourceSet(const QJsonObject& p, Call& c);
    QJsonValue  sinkSet(const QJsonObject& p, Call& c);
    QJsonValue  sequenceSet(const QJsonObject& p, Call& c);
    QJsonValue  poseTeachOnPart(const QJsonObject& p, Call& c);
    QJsonValue  jointsStoreInit(const QJsonObject& p, Call& c);
    QJsonValue  jointsToInit(const QJsonObject& p, Call& c);
    QJsonValue  mateAdd(const QJsonObject& p, Call& c);
    QJsonValue  mateList(const QJsonObject& p, Call& c);
    QJsonValue  mateSet(const QJsonObject& p, Call& c);
    QJsonValue  mateRemove(const QJsonObject& p, Call& c);
    QJsonValue  assemblySolve(const QJsonObject& p, Call& c);
    QJsonValue  sceneRaycast(const QJsonObject& p, Call& c);
    QJsonValue  measureDistance(const QJsonObject& p, Call& c);
    QJsonValue  objectShowAll(const QJsonObject& p, Call& c);
    QJsonValue  sceneExport(const QJsonObject& p, Call& c);
    QJsonValue  templateOpen(const QJsonObject& p, Call& c);
    QJsonValue  componentInsert(const QJsonObject& p, Call& c);
    QJsonValue  selectionGet(const QJsonObject& p, Call& c);
    QJsonValue  selectionSet(const QJsonObject& p, Call& c);
    // A walk request for the robot in `p` with the gait options in `p`
    // Builders, analysis and motion clips (ApiRobots.cpp)
    QJsonObject placeBuilt(SceneGraph& built, const QJsonObject& p);
    int         motionParam(const QJsonObject& p, const QString& key) const;
    int         robotForTake(const QJsonObject& p, const take::Take& t) const;
    QJsonObject addClip(const QJsonObject& p, take::Take t, const QString& fallbackName);
    QJsonValue  robotPresets(const QJsonObject& p, Call& c);
    QJsonValue  robotSpecDefs(const QJsonObject& p, Call& c);
    QJsonValue  robotBuild(const QJsonObject& p, Call& c);
    QJsonValue  humanoidPresets(const QJsonObject& p, Call& c);
    QJsonValue  humanoidSpecDefs(const QJsonObject& p, Call& c);
    QJsonValue  humanoidBuild(const QJsonObject& p, Call& c);
    QJsonValue  robotAnalyze(const QJsonObject& p, Call& c);
    QJsonValue  motionAdd(const QJsonObject& p, Call& c);
    QJsonValue  motionImport(const QJsonObject& p, Call& c);
    QJsonValue  motionGet(const QJsonObject& p, Call& c);
    QJsonValue  motionExport(const QJsonObject& p, Call& c);
    QJsonValue  motionGenerate(const QJsonObject& p, Call& c);
    QJsonValue  motionTrain(const QJsonObject& p, Call& c);

    // External I/O (ApiIo.cpp)
    class ModbusServer* modbus();
    class OpcUaServer*  opcua();
    class OpcUaClient*  uaClient();
    using UaArm = std::function<void(std::function<void(QJsonObject)> done, QObject* guard)>;
    void        answerWhen(Call& c, double seconds, const UaArm& arm);
    void        requireUaConnected();
    QJsonObject uaStatusJson() const;
    QJsonObject uaValueJson(const QString& node) const;
    void        withUaValue(Call& c, const QString& node, std::function<QJsonObject()> then);
    QJsonValue  modbusStatus(const QJsonObject& p, Call& c);
    QJsonValue  modbusStart(const QJsonObject& p, Call& c);
    QJsonValue  modbusStop(const QJsonObject& p, Call& c);
    QJsonValue  modbusAssign(const QJsonObject& p, Call& c);
    QJsonValue  opcuaStatus(const QJsonObject& p, Call& c);
    QJsonValue  opcuaStart(const QJsonObject& p, Call& c);
    QJsonValue  opcuaStop(const QJsonObject& p, Call& c);
    QJsonValue  opcuaNodes(const QJsonObject& p, Call& c);
    QJsonValue  uaClientStatus(const QJsonObject& p, Call& c);
    QJsonValue  uaClientConnect(const QJsonObject& p, Call& c);
    QJsonValue  uaClientDisconnect(const QJsonObject& p, Call& c);
    QJsonValue  uaClientBrowse(const QJsonObject& p, Call& c);
    QJsonValue  uaClientRead(const QJsonObject& p, Call& c);
    QJsonValue  uaClientWrite(const QJsonObject& p, Call& c);
    QJsonValue  uaClientCall(const QJsonObject& p, Call& c);

    AutomationEngine::WalkRequest walkRequest(const QJsonObject& p, const Robot& r) const;
    QJsonValue submitWalk(const QJsonObject& p, Call& c, AutomationEngine::WalkRequest w, const QString& label);

    SceneGraph*       m_scene;
    SimulationEngine* m_sim;
    QTcpServer*       m_server = nullptr;
    QTcpServer*       m_server6 = nullptr;   // ::1 too, when on localhost (TcpListen.h)
    struct PeerRt {
        Sender      send;
        QString     client;                      // from hello
        QTcpSocket* socket = nullptr;            // null: an in-process peer
        QByteArray  buffer;
    };
    std::map<int, PeerRt> m_peers;
    QHash<QTcpSocket*, int> m_socketPeer;
    int               m_nextPeer = 1;
    std::map<QString, Handler> m_extra;          // registerMethod
    bool              m_app = false;
    std::vector<Pending> m_pending;
    struct TakeRt {
        int         peer = 0;                    // dropped when it goes
        std::unique_ptr<take::Recorder> recorder;
    };
    std::map<int, TakeRt> m_takes;
    int               m_nextTake = 1;
    QString           m_error;
    QString           m_projectPath;
    std::function<bool()> m_unsaved;
    long              m_requests = 0;
    class ModbusServer* m_modbus = nullptr;
    class OpcUaServer*  m_opcua = nullptr;
    class OpcUaClient*  m_uaClient = nullptr;
    struct UaValue {
        QVariant value;
        QString  type, status, name;
        bool     writable = false;
        bool     have = false;   // a value has arrived
    };
    QHash<QString, UaValue> m_uaValues;   // nodes read through the client (subscribed)
};
