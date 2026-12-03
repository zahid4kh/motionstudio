// Robot API: the robot and humanoid builders, robot analysis, and motion
// clips (add, import, export, generate, train).
#include "ApiServer.h"
#include "ApiCommon.h"
#include "../automation/Learn.h"
#include "../automation/Take.h"
#include "../physics/SimulationEngine.h"
#include "../robot/HumanoidBuilder.h"
#include "../robot/RobotAnalysis.h"
#include "../robot/RobotBuilder.h"
#include "../scene/SceneMerge.h"
#include <QFileInfo>
#include <QFutureWatcher>
#include <QJsonArray>
#include <QtConcurrent/QtConcurrentRun>
#include <set>
#include <cmath>

using namespace apicommon;

namespace {

constexpr double kM = 1000.0;   // m → mm

// Picks a preset by exact name, else the first whose name contains it
template <class P>
int presetIndex(const std::vector<P>& list, const QString& name, const QString& what) {
    for (size_t i = 0; i < list.size(); ++i) if (list[i].name.compare(name, Qt::CaseInsensitive) == 0) return int(i);
    for (size_t i = 0; i < list.size(); ++i) if (list[i].name.contains(name, Qt::CaseInsensitive)) return int(i);
    QStringList names;
    for (const P& p : list) names << p.name;
    fail("not_found", QString("there is no %1 preset \"%2\": %3").arg(what, name, names.join(", ")));
}

QStringList robotStyleKeys() {
    QStringList keys;
    for (int i = 0; i < robot::styleNames().size(); ++i) {
        robot::Spec s;
        s.style = robot::Style(i);
        keys << robot::toJson(s).value("style").toString();
    }
    return keys;
}

QString robotToolKey(robot::Tool t) {
    robot::Spec s;
    s.tool = t;
    return robot::toJson(s).value("tool").toString();
}

QString kindKey(robot::Kind k) {
    return k == robot::Kind::Scara ? "scara" : k == robot::Kind::Palletizer ? "palletizer" : "articulated";
}

robot::Kind kindFromKey(const QString& k) {
    const QString l = k.toLower();
    if (l == "scara") return robot::Kind::Scara;
    if (l == "palletizer") return robot::Kind::Palletizer;
    if (l == "articulated" || l == "6-axis" || l == "6axis") return robot::Kind::Articulated;
    fail("bad_request", QString("\"kind\" is articulated, scara or palletizer, not \"%1\"").arg(k));
}

// Robot spec in API units: dimensions in mm, sliding axes in mm
QJsonObject robotSpecJson(const robot::Spec& s) {
    QJsonObject o = robot::toJson(s);
    QJsonObject dims;
    for (auto it = s.dims.begin(); it != s.dims.end(); ++it) dims[it.key()] = roundMm(it.value() * kM);
    o["dims"] = dims;
    const std::vector<robot::AxisDef> defs = robot::axisDefs(s.kind);
    QJsonArray axes;
    for (size_t i = 0; i < s.axes.size(); ++i) {
        const robot::AxisSpec& a = s.axes[i];
        const double k = i < defs.size() && defs[i].prismatic ? kM : 1.0;
        axes.append(QJsonObject{{"name", i < defs.size() ? defs[i].name : QString()},
                                {"min", round6(a.min * k)}, {"max", round6(a.max * k)}, {"speed", round6(a.speed * k)},
                                {"accel", round6(a.accel * k)}, {"home", round6(a.home * k)}});
    }
    o["axes"] = axes;
    o["schemeName"] = robot::colorSchemes()[size_t(std::clamp(s.scheme, 0, int(robot::colorSchemes().size()) - 1))].name;
    return o;
}

int schemeIndex(const QJsonValue& v) {
    if (v.isDouble()) {
        const int i = v.toInt();
        if (i < 0 || i >= int(robot::colorSchemes().size()))
            fail("bad_request", QString("\"scheme\" is 0 … %1").arg(robot::colorSchemes().size() - 1));
        return i;
    }
    QStringList names;
    for (size_t i = 0; i < robot::colorSchemes().size(); ++i) {
        if (robot::colorSchemes()[i].name.compare(v.toString(), Qt::CaseInsensitive) == 0) return int(i);
        names << robot::colorSchemes()[i].name;
    }
    fail("bad_request", QString("there is no colour scheme \"%1\": %2").arg(v.toString(), names.join(", ")));
}

// `over` (API units) on top of `base`; values out of range are errors
robot::Spec robotSpecFrom(robot::Spec base, const QJsonObject& over) {
    if (over.contains("kind")) {
        const robot::Kind k = kindFromKey(over.value("kind").toString());
        if (k != base.kind) base = robot::defaultSpec(k);
    }
    QJsonObject j = robot::toJson(base);
    for (const QString& key : {"name", "prefix"})
        if (over.contains(key)) j[key] = over.value(key).toString();
    for (const QString& key : {"linkScale", "toolScale"}) {
        if (!over.contains(key)) continue;
        const double v = over.value(key).toDouble(-1);
        if (v < 0.3 || v > 3) fail("bad_request", QString("\"%1\" is 0.3 … 3").arg(key));
        j[key] = v;
    }
    if (over.contains("scheme")) j["scheme"] = schemeIndex(over.value("scheme"));
    if (over.contains("style")) {
        const QStringList keys = robotStyleKeys();
        const QString v = over.value("style").toString();
        int i = int(keys.indexOf(v));
        if (i < 0) i = int(robot::styleNames().indexOf(v));
        if (i < 0) fail("bad_request", QString("\"style\" is one of %1").arg(keys.join(", ")));
        j["style"] = keys[i];
    }
    if (over.contains("tool")) {
        const QString v = over.value("tool").toString();
        QStringList keys;
        QString found;
        for (const robot::ToolDef& t : robot::toolDefs()) {
            keys << robotToolKey(t.tool);
            if (keys.back().compare(v, Qt::CaseInsensitive) == 0 || t.name.compare(v, Qt::CaseInsensitive) == 0) found = keys.back();
        }
        if (found.isEmpty()) fail("bad_request", QString("\"tool\" is one of %1").arg(keys.join(", ")));
        j["tool"] = found;
    }
    QJsonObject dims = j.value("dims").toObject();
    const QJsonObject overDims = over.value("dims").toObject();
    const std::vector<robot::DimensionDef> dd = robot::dimensionDefs(base.kind);
    for (auto it = overDims.begin(); it != overDims.end(); ++it) {
        const robot::DimensionDef* d = nullptr;
        QStringList keys;
        for (const robot::DimensionDef& x : dd) {
            keys << x.key;
            if (x.key == it.key() || x.symbol == it.key()) d = &x;
        }
        if (!d) fail("bad_request", QString("a %1 has no dimension \"%2\": %3").arg(kindKey(base.kind), it.key(), keys.join(", ")));
        const double mm = it.value().toDouble(NAN);
        if (!(mm >= d->min * kM - 1e-6 && mm <= d->max * kM + 1e-6))
            fail("bad_request", QString("%1 (%2) is %3 … %4 mm").arg(d->symbol, d->label).arg(d->min * kM).arg(d->max * kM));
        dims[d->key] = mm / kM;
    }
    j["dims"] = dims;
    QJsonArray axes = j.value("axes").toArray();
    const QJsonArray overAxes = over.value("axes").toArray();
    const std::vector<robot::AxisDef> ad = robot::axisDefs(base.kind);
    if (overAxes.size() > axes.size()) fail("bad_request", QString("a %1 has %2 axes").arg(kindKey(base.kind)).arg(axes.size()));
    for (int i = 0; i < overAxes.size(); ++i) {
        const QJsonObject a = overAxes[i].toObject();
        QJsonObject x = axes[i].toObject();
        const double k = size_t(i) < ad.size() && ad[size_t(i)].prismatic ? kM : 1.0;
        for (const QString& key : {"min", "max", "speed", "accel", "home"})
            if (a.contains(key)) x[key] = a.value(key).toDouble() / k;
        axes[i] = x;
    }
    j["axes"] = axes;
    return robot::fromJson(j);
}

const QStringList kBases{"legs", "pedestal"};
const QStringList kHands{"mitten", "gripper", "fingers"};
const QStringList kStyles{"android", "mechanical", "slim"};

QJsonObject humanoidSpecJson(const humanoid::Spec& s) {
    QJsonObject o = humanoid::toJson(s);
    QJsonObject dims;
    for (auto it = s.dims.begin(); it != s.dims.end(); ++it) dims[it.key()] = roundMm(it.value() * kM);
    o["dims"] = dims;
    o["style"] = kStyles.value(int(s.style));
    o["height"] = roundMm(humanoid::height(s) * kM);
    o["actuators"] = humanoid::jointCount(s);
    return o;
}

humanoid::Spec humanoidSpecFrom(humanoid::Spec base, const QJsonObject& over) {
    QJsonObject j = humanoid::toJson(base);
    if (over.contains("name")) j["name"] = over.value("name").toString();
    // By key ("pedestal") or by the builder's label ("Pedestal (upper body)")
    auto pick = [&](const QString& key, const QStringList& keys, const QStringList& labels) {
        if (!over.contains(key)) return;
        const QString v = over.value(key).toString();
        for (int i = 0; i < keys.size(); ++i)
            if (keys[i].compare(v, Qt::CaseInsensitive) == 0 || labels.value(i).compare(v, Qt::CaseInsensitive) == 0) {
                if (key == "style") j[key] = i;
                else j[key] = keys[i];
                return;
            }
        fail("bad_request", QString("\"%1\" is one of %2").arg(key, keys.join(", ")));
    };
    pick("base", kBases, humanoid::baseNames());
    pick("hand", kHands, humanoid::handNames());
    pick("style", kStyles, humanoid::styleNames());
    if (over.contains("scheme")) j["scheme"] = schemeIndex(over.value("scheme"));
    if (over.contains("bulk")) {
        const double v = over.value("bulk").toDouble(-1);
        if (v < 0.5 || v > 2) fail("bad_request", "\"bulk\" is 0.5 … 2");
        j["bulk"] = v;
    }
    if (over.contains("demo")) j["demo"] = over.value("demo").toBool();
    const humanoid::Base b = j.value("base").toString() == "pedestal" ? humanoid::Base::Pedestal : humanoid::Base::Legs;
    QJsonObject dims = j.value("dims").toObject();
    const QJsonObject overDims = over.value("dims").toObject();
    const std::vector<robot::DimensionDef> dd = humanoid::dimensionDefs(b);
    for (auto it = overDims.begin(); it != overDims.end(); ++it) {
        const robot::DimensionDef* d = nullptr;
        QStringList keys;
        for (const robot::DimensionDef& x : dd) {
            keys << x.key;
            if (x.key == it.key() || x.symbol == it.key()) d = &x;
        }
        if (!d) fail("bad_request", QString("this humanoid has no dimension \"%1\": %2").arg(it.key(), keys.join(", ")));
        const double mm = it.value().toDouble(NAN);
        if (!(mm >= d->min * kM - 1e-6 && mm <= d->max * kM + 1e-6))
            fail("bad_request", QString("%1 (%2) is %3 … %4 mm").arg(d->symbol, d->label).arg(d->min * kM).arg(d->max * kM));
        dims[d->key] = mm / kM;
    }
    j["dims"] = dims;
    QJsonObject joints = j.value("joints").toObject();
    const QJsonObject overJoints = over.value("joints").toObject();
    for (auto it = overJoints.begin(); it != overJoints.end(); ++it) {
        if (!humanoid::jointDef(it.key())) {
            QStringList keys;
            for (const humanoid::JointDef& d : humanoid::jointDefs()) keys << d.key;
            fail("bad_request", QString("there is no humanoid joint \"%1\": %2").arg(it.key(), keys.join(", ")));
        }
        QJsonObject x = joints.value(it.key()).toObject();
        const QJsonObject a = it.value().toObject();
        if (a.contains("enabled")) x["on"] = a.value("enabled").toBool();
        for (const QString& key : {"on", "min", "max", "home", "speed", "accel"})
            if (a.contains(key)) x[key] = a.value(key);
        joints[it.key()] = x;
    }
    j["joints"] = joints;
    humanoid::Spec s = humanoid::fromJson(j);
    if (over.contains("height")) {
        const double mm = over.value("height").toDouble(-1);
        if (mm < 300 || mm > 3000) fail("bad_request", "\"height\" is 300 … 3000 mm");
        humanoid::scaleToHeight(s, mm / kM);
    }
    return s;
}

QJsonArray dimensionDefsJson(const std::vector<robot::DimensionDef>& defs) {
    QJsonArray a;
    for (const robot::DimensionDef& d : defs)
        a.append(QJsonObject{{"key", d.key}, {"symbol", d.symbol}, {"label", d.label}, {"description", d.description},
                             {"min", roundMm(d.min * kM)}, {"max", roundMm(d.max * kM)}, {"default", roundMm(d.value * kM)}});
    return a;
}

QJsonArray colourSchemes() {
    QJsonArray a;
    for (size_t i = 0; i < robot::colorSchemes().size(); ++i)
        a.append(QJsonObject{{"index", int(i)}, {"name", robot::colorSchemes()[i].name}});
    return a;
}

std::set<QString> namesOf(const SceneGraph& g) {
    std::set<QString> n;
    for (const auto& [id, s] : g.allSignals()) n.insert("signal:" + s.name);
    for (const auto& [id, s] : g.allPoses()) n.insert("pose:" + s.name);
    for (const auto& [id, s] : g.allSequences()) n.insert("sequence:" + s.name);
    return n;
}

} // namespace

// ── Builders ─────────────────────────────────────────────────────────────────

QJsonValue ApiServer::robotPresets(const QJsonObject&, Call&) {
    QJsonArray out;
    for (const robot::Preset& p : robot::presets())
        out.append(QJsonObject{{"name", p.name}, {"description", p.description}, {"kind", kindKey(p.spec.kind)},
                               {"axes", robot::axisCount(p.spec.kind)}, {"tool", robotToolKey(p.spec.tool)}});
    return out;
}

QJsonValue ApiServer::robotSpecDefs(const QJsonObject& p, Call&) {
    robot::Spec s = given(p, "preset") ? robot::presets()[size_t(presetIndex(robot::presets(), text(p, "preset"), "robot"))].spec
                                       : robot::defaultSpec(given(p, "kind") ? kindFromKey(text(p, "kind")) : robot::Kind::Articulated);
    QJsonArray axes;
    for (const robot::AxisDef& a : robot::axisDefs(s.kind)) {
        const double k = a.prismatic ? kM : 1.0;
        axes.append(QJsonObject{{"name", a.name}, {"role", a.role}, {"prismatic", a.prismatic},
                                {"unit", a.prismatic ? "mm" : "deg"},
                                {"min", a.defaults.min * k}, {"max", a.defaults.max * k}, {"speed", a.defaults.speed * k},
                                {"accel", a.defaults.accel * k}, {"home", a.defaults.home * k}});
    }
    QJsonArray tools;
    for (const robot::ToolDef& t : robot::toolDefs())
        tools.append(QJsonObject{{"key", robotToolKey(t.tool)}, {"name", t.name}, {"description", t.description}});
    return QJsonObject{{"kind", kindKey(s.kind)},
                       {"spec", robotSpecJson(s)},
                       {"dimensions", dimensionDefsJson(robot::dimensionDefs(s.kind))},
                       {"axes", axes},
                       {"styles", QJsonArray::fromStringList(robotStyleKeys())},
                       {"tools", tools},
                       {"schemes", colourSchemes()},
                       {"kinds", QJsonArray{"articulated", "scara", "palletizer"}}};
}

QJsonValue ApiServer::humanoidPresets(const QJsonObject&, Call&) {
    QJsonArray out;
    for (const humanoid::Preset& p : humanoid::presets())
        out.append(QJsonObject{{"name", p.name}, {"description", p.description},
                               {"base", p.spec.base == humanoid::Base::Legs ? "legs" : "pedestal"},
                               {"height", roundMm(humanoid::height(p.spec) * kM)}, {"actuators", humanoid::jointCount(p.spec)}});
    return out;
}

QJsonValue ApiServer::humanoidSpecDefs(const QJsonObject& p, Call&) {
    humanoid::Spec s = given(p, "preset")
                           ? humanoid::presets()[size_t(presetIndex(humanoid::presets(), text(p, "preset"), "humanoid"))].spec
                           : humanoid::defaultSpec();
    if (given(p, "base")) s = humanoidSpecFrom(s, QJsonObject{{"base", p.value("base")}});
    QJsonArray joints;
    for (const humanoid::JointDef& d : humanoid::jointDefs())
        joints.append(QJsonObject{{"key", d.key}, {"label", d.label}, {"group", d.group}, {"sided", d.sided},
                                  {"positive", d.positive},
                                  {"names", d.sided ? QJsonArray{"L" + d.key, "R" + d.key} : QJsonArray{d.key}},
                                  {"defaults", QJsonObject{{"enabled", d.defaults.enabled}, {"min", d.defaults.min},
                                                           {"max", d.defaults.max}, {"home", d.defaults.home},
                                                           {"speed", d.defaults.speed}, {"accel", d.defaults.accel}}}});
    return QJsonObject{{"spec", humanoidSpecJson(s)},
                       {"dimensions", dimensionDefsJson(humanoid::dimensionDefs(s.base))},
                       {"joints", joints},
                       {"bases", QJsonArray::fromStringList(kBases)},
                       {"hands", QJsonArray::fromStringList(kHands)},
                       {"styles", QJsonArray::fromStringList(kStyles)},
                       {"schemes", colourSchemes()}};
}

// Merges a scratch scene with one machine into ours and describes the result
QJsonObject ApiServer::placeBuilt(SceneGraph& built, const QJsonObject& p) {
    const int parent = objectOrNull(p, "parent");
    const std::set<QString> before = namesOf(*m_scene);
    const std::vector<int> roots = mergeScene(*m_scene, built, parent);
    if (roots.empty()) fail("bad_request", "nothing was built");
    const int root = roots.front();
    if (given(p, "position")) applyObject(root, QJsonObject{{"position", p.value("position")}, {"frame", p.value("frame")}}, false);
    QJsonObject o{{"object", objectInfo(root)}};
    for (const Robot& r : findRobots(*m_scene)) {
        if (r.root != root && !inSubtree(*m_scene, root, r.root)) continue;
        QJsonArray acts, tools;
        for (int j : r.joints) if (const Motor* m = m_scene->motorForJoint(j)) acts.append(m->name);
        for (int t : r.tools) tools.append(pathOf(*m_scene, t));
        o["robot"] = r.path;
        o["actuators"] = acts;
        o["tools"] = tools;
        break;
    }
    QJsonArray signals_, poses, sequences;
    for (const QString& n : namesOf(*m_scene)) {
        if (before.count(n)) continue;
        const QString kind = n.section(':', 0, 0), name = n.section(':', 1);
        (kind == "signal" ? signals_ : kind == "pose" ? poses : sequences).append(name);
    }
    o["signals"] = signals_;
    o["poses"] = poses;
    o["sequences"] = sequences;
    m_scene->notifyAutomationChanged();
    emit statusMessage(QString("An agent built %1").arg(m_scene->getObject(root)->name));
    return o;
}

QJsonValue ApiServer::robotBuild(const QJsonObject& p, Call&) {
    requireEditable();
    robot::Spec base = given(p, "preset") ? robot::presets()[size_t(presetIndex(robot::presets(), text(p, "preset"), "robot"))].spec
                                          : robot::defaultSpec(robot::Kind::Articulated);
    QJsonObject over = p.value("spec").toObject();
    if (given(p, "name")) over["name"] = p.value("name");
    const robot::Spec spec = robotSpecFrom(base, over);
    SceneGraph built;
    robot::build(built, spec);
    QJsonObject o = placeBuilt(built, p);
    o["spec"] = robotSpecJson(spec);
    return o;
}

QJsonValue ApiServer::humanoidBuild(const QJsonObject& p, Call&) {
    requireEditable();
    humanoid::Spec base = given(p, "preset")
                              ? humanoid::presets()[size_t(presetIndex(humanoid::presets(), text(p, "preset"), "humanoid"))].spec
                              : humanoid::defaultSpec();
    QJsonObject over = p.value("spec").toObject();
    if (given(p, "name")) over["name"] = p.value("name");
    if (given(p, "height")) over["height"] = p.value("height");
    if (!over.contains("demo")) over["demo"] = flag(p, "demo", false);
    const humanoid::Spec spec = humanoidSpecFrom(base, over);
    SceneGraph built;
    humanoid::build(built, spec);
    QJsonObject o = placeBuilt(built, p);
    o["spec"] = humanoidSpecJson(spec);
    return o;
}

// ── Analysis ─────────────────────────────────────────────────────────────────

QJsonValue ApiServer::robotAnalyze(const QJsonObject& p, Call&) {
    const Robot r = robotParam(p);
    const int tool = toolParam(p, r);
    const int samples = std::clamp(int(number(p, "samples", 8000)), 500, 100000);
    const robot::Analysis a = robot::analyze(*m_scene, tool, samples);
    if (!a.error.isEmpty()) fail("bad_request", a.error);
    QJsonArray axes;
    for (const robot::AxisInfo& x : a.axes) {
        const double k = x.prismatic ? kM : 1.0;
        axes.append(QJsonObject{{"name", x.name}, {"prismatic", x.prismatic}, {"continuous", x.continuous},
                                {"min", round6(x.min * k)}, {"max", round6(x.max * k)}, {"value", round6(x.value * k)},
                                {"speed", round6(x.speed * k)}, {"accel", round6(x.accel * k)},
                                {"moveTime", round6(x.moveTime)},
                                {"dh", QJsonObject{{"a", roundMm(x.a * kM)}, {"alpha", round6(x.alpha)}, {"d", roundMm(x.d * kM)}}},
                                {"point", vecJson(x.point)}, {"axis", vecJson(x.axis, 1.0)}});
    }
    return QJsonObject{
        {"robot", r.name},
        {"tool", pathOf(*m_scene, a.toolId)},
        {"axes", axes},
        {"samples", a.samples},
        {"reach", QJsonObject{{"min", roundMm(a.minReach * kM)}, {"max", roundMm(a.maxReach * kM)}}},
        {"height", QJsonObject{{"min", roundMm(a.minHeight * kM)}, {"max", roundMm(a.maxHeight * kM)}}},
        {"volume", round6(a.volume)},
        {"sweep", round6(a.sweep)},
        {"base", QJsonObject{{"point", vecJson(a.basePoint)}, {"axis", vecJson(a.baseAxis, 1.0)}, {"vertical", a.verticalBase}}},
        {"now", QJsonObject{{"tcp", vecJson(a.tcp)}, {"reach", roundMm(a.reachNow * kM)}, {"dexterity", round6(a.dexterity)},
                            {"manipulability", round6(a.manipulability)}, {"warnings", QJsonArray::fromStringList(a.warnings)}}}};
}

// ── Motion clips ─────────────────────────────────────────────────────────────

int ApiServer::motionParam(const QJsonObject& p, const QString& key) const {
    const QString name = text(p, key);
    for (const auto& [id, m] : m_scene->allMotions()) if (m.name == name) return id;
    for (const auto& [id, m] : m_scene->allLearned()) if (m.name == name) return id;
    QStringList names;
    for (const auto& [id, m] : m_scene->allMotions()) names << m.name;
    for (const auto& [id, m] : m_scene->allLearned()) names << m.name;
    fail("not_found", QString("there is no motion \"%1\"%2").arg(name, names.isEmpty() ? QString() : ": " + listOf(names)));
}

// The robot a take belongs to: the one given, the one it names, else the one whose actuators fit it best
int ApiServer::robotForTake(const QJsonObject& p, const take::Take& t) const {
    if (given(p, "robot")) return robotParam(p).root;
    const QStringList cols = t.jointColumns();
    int robot = -1, best = 0;
    for (const Robot& r : findRobots(*m_scene)) {
        if (r.name == t.robot || r.path == t.robot) return r.root;
        int fit = 0;
        for (int jid : r.joints) if (const Motor* mo = m_scene->motorForJoint(jid); mo && cols.contains(mo->name)) ++fit;
        if (fit > best) { best = fit; robot = r.root; }
    }
    if (robot == -1) fail("not_found", "no robot in the scene has the take's joints; give \"robot\"");
    return robot;
}

QJsonObject ApiServer::addClip(const QJsonObject& p, take::Take t, const QString& fallbackName) {
    const int robot = robotForTake(p, t);
    QString name = given(p, "name") ? text(p, "name") : fallbackName;
    for (const auto& [id, m] : m_scene->allMotions())
        if (m.name == name) {
            if (!flag(p, "replace", false)) fail("exists", QString("there is already a motion \"%1\" (replace: true)").arg(name));
            m_scene->removeMotion(id);
            break;
        }
    for (const auto& [id, m] : m_scene->allLearned())
        if (m.name == name) fail("exists", QString("\"%1\" is a learned motion").arg(name));
    QStringList unknown;
    std::set<QString> acts;
    for (const Robot& r : findRobots(*m_scene))
        if (r.root == robot)
            for (int j : r.joints) if (const Motor* m = m_scene->motorForJoint(j)) acts.insert(m->name);
    for (const QString& c : t.jointColumns()) if (!acts.count(c)) unknown << c;
    t.robot = pathOf(*m_scene, robot);
    MotionClip m;
    m.name = m_scene->makeMotionName(name);
    m.robotId = robot;
    m.take = std::make_shared<take::Take>(std::move(t));
    const int id = m_scene->addMotion(m);
    m_scene->notifyAutomationChanged();
    QJsonObject o = motionInfo(id);
    if (!unknown.isEmpty()) o["unknownColumns"] = QJsonArray::fromStringList(unknown);
    return o;
}

namespace {
take::Take takeFromRows(const QJsonObject& p) {
    take::Take t;
    if (given(p, "csv")) {
        QString err;
        if (!take::Take::fromCsv(text(p, "csv"), &t, &err)) fail("bad_request", "the CSV can't be read: " + err);
        return t;
    }
    const QJsonArray cols = p.value("columns").toArray();
    const QJsonArray rows = p.value("rows").toArray();
    if (cols.isEmpty() || rows.isEmpty()) fail("bad_request", "give \"columns\" and \"rows\", or \"csv\"");
    for (const QJsonValue& v : cols) t.columns << v.toString();
    if (!t.columns.contains("t")) fail("bad_request", "a take needs a \"t\" column (seconds)");
    for (int i = 0; i < rows.size(); ++i) {
        const QJsonArray row = rows[i].toArray();
        if (row.size() != cols.size()) fail("bad_request", QString("row %1 has %2 values for %3 columns").arg(i).arg(row.size()).arg(cols.size()));
        std::vector<double> v;
        for (const QJsonValue& x : row) {
            if (!x.isDouble()) fail("bad_request", QString("row %1 has a value that is not a number").arg(i));
            v.push_back(x.toDouble());
        }
        t.rows.push_back(std::move(v));
    }
    return t;
}

// A learned model's clip (or a blend of two) as a take
take::Take generated(const learn::AnimationModel& a, const QJsonObject& p) {
    const QString clip = given(p, "clip") ? text(p, "clip") : a.clips.value(0);
    const std::vector<double> w = a.weights(clip, text(p, "blendClip", false), std::clamp(number(p, "blend", 0), 0.0, 1.0));
    if (w.empty()) fail("not_found", QString("the model has no clip \"%1\": %2").arg(clip, a.clips.join(", ")));
    return a.generate(w, number(p, "duration", 0), std::clamp(number(p, "rate", 50), 1.0, 500.0));
}
} // namespace

QJsonValue ApiServer::motionAdd(const QJsonObject& p, Call&) {
    take::Take t = takeFromRows(p);
    if (given(p, "rate")) t.rate = number(p, "rate", 0);
    return addClip(p, std::move(t), "Motion");
}

QJsonValue ApiServer::motionImport(const QJsonObject& p, Call&) {
    const QString path = text(p, "path");
    take::Take t;
    QString err;
    if (!take::Take::load(path, &t, &err)) fail("bad_request", QString("could not read %1: %2").arg(path, err));
    return addClip(p, std::move(t), QFileInfo(path).completeBaseName());
}

QJsonValue ApiServer::motionGet(const QJsonObject& p, Call&) {
    const int id = motionParam(p, "name");
    QJsonObject o = motionInfo(id);
    if (!flag(p, "rows", false)) return o;
    take::Take t;
    if (const MotionClip* m = m_scene->getMotion(id); m && m->take) t = *m->take;
    else if (const LearnedMotion* l = m_scene->getLearned(id); l && l->model) t = generated(*l->model, p);
    QJsonArray rows;
    for (const std::vector<double>& row : t.rows) {
        QJsonArray a;
        for (double v : row) a.append(std::round(v * 1000.0) / 1000.0);
        rows.append(a);
    }
    o["columns"] = QJsonArray::fromStringList(t.columns);
    o["rows"] = rows;
    return o;
}

QJsonValue ApiServer::motionExport(const QJsonObject& p, Call&) {
    const int id = motionParam(p, "name");
    QString path = text(p, "path");
    if (QFileInfo(path).suffix().isEmpty()) path += ".csv";
    take::Take t;
    int robot = -1;
    if (const MotionClip* m = m_scene->getMotion(id); m && m->take) { t = *m->take; robot = m->robotId; }
    else if (const LearnedMotion* l = m_scene->getLearned(id); l && l->model) { t = generated(*l->model, p); robot = l->robotId; }
    else fail("bad_request", "the motion holds no data");
    if (m_scene->getObject(robot)) t.robot = pathOf(*m_scene, robot);
    QString err;
    if (!t.save(path, &err)) fail("io_error", QString("could not save %1: %2").arg(path, err));
    return QJsonObject{{"path", QFileInfo(path).absoluteFilePath()}, {"frames", int(t.rows.size())},
                       {"duration", round6(t.duration())}};
}

QJsonValue ApiServer::motionGenerate(const QJsonObject& p, Call&) {
    const int id = motionParam(p, "model");
    const LearnedMotion* l = m_scene->getLearned(id);
    if (!l || !l->model) fail("bad_request", QString("\"%1\" is not a learned motion").arg(text(p, "model")));
    take::Take t = generated(*l->model, p);
    QJsonObject q = p;
    if (!given(q, "robot") && m_scene->getObject(l->robotId)) q["robot"] = pathOf(*m_scene, l->robotId);
    return addClip(q, std::move(t), l->name + " " + (given(p, "clip") ? text(p, "clip") : l->model->clips.value(0)));
}

QJsonValue ApiServer::motionTrain(const QJsonObject& p, Call& c) {
    const QJsonArray names = p.value("motions").toArray();
    std::vector<std::pair<QString, take::Take>> takes;
    int robot = -1;
    if (names.isEmpty()) {
        const Robot r = robotParam(p);
        robot = r.root;
        for (const auto& [id, m] : m_scene->allMotions())
            if (m.robotId == robot && m.take) takes.push_back({m.name, *m.take});
        if (takes.empty()) fail("not_found", QString("%1 has no recorded motions to learn").arg(r.name));
    } else {
        for (const QJsonValue& v : names) {
            const int id = motionParam(QJsonObject{{"m", v}}, "m");
            const MotionClip* m = m_scene->getMotion(id);
            if (!m || !m->take) fail("bad_request", QString("\"%1\" is not a recorded motion").arg(v.toString()));
            if (robot != -1 && m->robotId != robot) fail("bad_request", "the motions belong to different robots; train one robot's at a time");
            robot = m->robotId;
            takes.push_back({m->name, *m->take});
        }
    }
    const SceneObject* ro = m_scene->getObject(robot);
    const QString name = given(p, "name") ? text(p, "name") : m_scene->makeMotionName(ro ? ro->name + " moves" : QString("Learned"));
    for (const auto& [id, m] : m_scene->allMotions()) if (m.name == name) fail("exists", QString("there is already a motion \"%1\"").arg(name));
    for (const auto& [id, m] : m_scene->allLearned()) if (m.name == name) fail("exists", QString("there is already a motion \"%1\"").arg(name));
    learn::AnimationModel::Options opt;
    const QString quality = given(p, "quality") ? text(p, "quality").toLower() : QString("standard");
    opt.epochs = quality == "quick" ? 150 : quality == "thorough" ? 1200 : quality == "standard" ? 400 : -1;
    if (opt.epochs < 0) fail("bad_request", "\"quality\" is quick (150 passes), standard (400) or thorough (1200)");
    if (given(p, "epochs")) opt.epochs = std::clamp(int(number(p, "epochs", 400)), 10, 20000);

    struct Job {
        bool ok = false;
        QString error;
        learn::AnimationModel model;
    };
    c.async = true;
    const int peer = c.peer;
    const QJsonValue id = c.id;
    auto job = std::make_shared<Job>();
    auto* watcher = new QFutureWatcher<void>(this);
    connect(watcher, &QFutureWatcher<void>::finished, this, [=, this] {
        watcher->deleteLater();
        QJsonObject reply;
        try {
            if (!job->ok) fail("bad_request", "could not train: " + job->error);
            if (!m_scene->getObject(robot)) fail("not_found", "the robot was removed while training");
            LearnedMotion lm;
            lm.name = m_scene->makeMotionName(name);
            lm.robotId = robot;
            lm.model = std::make_shared<learn::AnimationModel>(std::move(job->model));
            const int lid = m_scene->addLearned(lm);
            m_scene->notifyAutomationChanged();
            emit statusMessage(QString("An agent trained %1").arg(lm.name));
            reply["result"] = motionInfo(lid);
        } catch (const ApiError& e) {
            reply["error"] = QJsonObject{{"code", e.code}, {"message", e.message}};
        }
        answerLater(peer, id, reply);
    });
    watcher->setFuture(QtConcurrent::run([job, takes = std::move(takes), opt] {
        job->ok = learn::AnimationModel::train(takes, opt, &job->model, &job->error);
    }));
    return {};
}
