// The API's edit side beyond the …add methods: changing definitions in place,
// teaching poses on parts, initial joint values, assembly mates, ray casts
// and measuring, URDF/MJCF export, and the shipped templates and components.
#include "ApiCommon.h"
#include "RobotFormats.h"
#include "../automation/Kinematics.h"
#include "../core/Catalog.h"
#include "../physics/SimulationEngine.h"
#include "../scene/Assembly.h"
#include "../scene/SceneMerge.h"
#include "../scene/SceneQuery.h"
#include "../serialization/ProjectSerializer.h"
#include <QFileInfo>
#include <QJsonArray>
#include <cmath>

using namespace apicommon;

namespace {

// `defaults` with `p` laid over it: for changes that leave out what stays
QJsonObject overlay(QJsonObject defaults, const QJsonObject& p) {
    for (auto it = p.begin(); it != p.end(); ++it) defaults[it.key()] = it.value();
    return defaults;
}

// Renames a symbol (signal, sequence, source, sink): checks the name and
// rewrites every expression that used the old one
QString renamed(SceneGraph& g, const QJsonObject& p, const QString& old, int id) {
    if (!given(p, "rename")) return old;
    const QString name = text(p, "rename");
    if (name == old) return old;
    checkSymbol(g, name, id);
    return name;
}

} // namespace

// ── Definitions in place ─────────────────────────────────────────────────────

QJsonValue ApiServer::signalDefine(const QJsonObject& p, Call&) {
    requireEditable();
    const QString name = text(p, "name");
    Signal* s = nullptr;
    for (const auto& [id, q] : m_scene->allSignals()) if (q.name == name) s = m_scene->getSignal(id);
    if (!s) fail("not_found", QString("there is no signal \"%1\"").arg(name));
    if (s->kind == SignalKind::Sensor) fail("bad_request", QString("%1 is a sensor: change it with sensor.set").arg(name));
    Signal next = *s;
    if (given(p, "kind")) {
        const QString k = text(p, "kind").toLower();
        if (k == "input") next.kind = SignalKind::Input;
        else if (k == "internal") next.kind = SignalKind::Internal;
        else if (k == "derived") next.kind = SignalKind::Derived;
        else fail("bad_request", "\"kind\" is \"input\", \"internal\" or \"derived\"");
    }
    if (given(p, "type")) {
        const QString t = text(p, "type").toLower();
        if (t == "bool") next.type = SignalType::Bool;
        else if (t == "int") next.type = SignalType::Int;
        else if (t == "real") next.type = SignalType::Real;
        else fail("bad_request", "\"type\" is \"bool\", \"int\" or \"real\"");
    }
    if (given(p, "value")) next.initialValue = number(p, "value", 0);
    next.initialValue = coerceSignal(next.type, next.initialValue);
    if (p.contains("expression")) next.expression = p.value("expression").toString().trimmed();
    if (next.kind == SignalKind::Derived) {
        if (next.expression.isEmpty()) fail("bad_request", "a derived signal needs an \"expression\"");
    }
    if (p.contains("description")) next.description = p.value("description").toString();
    if (p.contains("address")) next.ioAddress = p.value("address").isNull() ? -1 : int(number(p, "address", -1));
    const QString newName = renamed(*m_scene, p, s->name, s->id);
    *s = next;
    if (newName != name) {
        s->name = newName;
        m_scene->renameSymbolReferences(name, newName);
    }
    m_scene->notifyAutomationChanged();
    return signalJson(*s);
}

QJsonValue ApiServer::sensorSet(const QJsonObject& p, Call&) {
    requireEditable();
    const QString name = text(p, "name");
    Signal* s = nullptr;
    for (const auto& [id, q] : m_scene->allSignals()) if (q.name == name && q.kind == SignalKind::Sensor) s = m_scene->getSignal(id);
    if (!s) fail("not_found", QString("there is no sensor \"%1\"").arg(name));
    // What is left out stays: the current settings, in the mount's frame
    QJsonObject cur = sensorJson(s->sensor);
    if (given(p, "frame")) { cur.remove("at"); cur.remove("direction"); cur.remove("size"); }
    if (cur.value("mount").isNull()) cur.remove("mount");
    if (given(p, "size")) cur.remove("bounds");
    if (flag(p, "bounds", false)) cur.remove("size");
    SensorConfig cfg = s->sensor;
    readSensor(cfg, overlay(cur, p), false);
    const QString newName = renamed(*m_scene, p, s->name, s->id);
    s->sensor = cfg;
    s->type = sensorSignalType(cfg.type);
    if (p.contains("description")) s->description = p.value("description").toString();
    if (newName != name) {
        s->name = newName;
        m_scene->renameSymbolReferences(name, newName);
    }
    m_scene->notifyAutomationChanged();
    return signalJson(*s);
}

QJsonValue ApiServer::sourceSet(const QJsonObject& p, Call&) {
    requireEditable();
    const QString name = text(p, "name");
    PartSource* s = nullptr;
    for (const auto& [id, q] : m_scene->allSources()) if (q.name == name) s = m_scene->getSource(id);
    if (!s) fail("not_found", QString("there is no source \"%1\"").arg(name));
    PartSource next = *s;
    if (given(p, "template")) next.templateId = objectParam("template", text(p, "template"));
    if (given(p, "interval")) { next.mode = SourceMode::Interval; next.interval = exprParam(p, "interval"); }
    if (given(p, "trigger")) { next.mode = SourceMode::Trigger; next.trigger = text(p, "trigger"); }
    if (p.contains("enable")) next.enable = p.value("enable").toString().trimmed();
    if (given(p, "max")) next.maxCount = int(number(p, "max", 0));
    if (given(p, "whenClear")) next.whenClear = flag(p, "whenClear", true);
    const QString newName = renamed(*m_scene, p, s->name, s->id);
    *s = next;
    if (newName != name) { s->name = newName; m_scene->renameSymbolReferences(name, newName); }
    m_scene->notifyAutomationChanged();
    return sourceInfo(*s);
}

QJsonValue ApiServer::sinkSet(const QJsonObject& p, Call&) {
    requireEditable();
    const QString name = text(p, "name");
    PartSink* s = nullptr;
    for (const auto& [id, q] : m_scene->allSinks()) if (q.name == name) s = m_scene->getSink(id);
    if (!s) fail("not_found", QString("there is no sink \"%1\"").arg(name));
    QJsonObject cur = sensorJson(s->zone);
    cur.remove("type");
    cur.remove("detects");
    if (given(p, "frame")) { cur.remove("at"); cur.remove("size"); }
    if (cur.value("mount").isNull()) cur.remove("mount");
    if (given(p, "size")) cur.remove("bounds");
    if (flag(p, "bounds", false)) cur.remove("size");
    SensorConfig zone = s->zone;
    readSensor(zone, overlay(cur, p), true);
    int sourceId = s->sourceId;
    if (p.contains("source")) {
        sourceId = -1;
        if (!p.value("source").isNull()) {
            const QString src = text(p, "source");
            for (const auto& [id, q] : m_scene->allSources()) if (q.name == src) sourceId = id;
            if (sourceId == -1) fail("not_found", QString("there is no source \"%1\"").arg(src));
        }
    }
    const QString newName = renamed(*m_scene, p, s->name, s->id);
    s->zone = zone;
    s->sourceId = sourceId;
    if (p.contains("enable")) s->enable = p.value("enable").toString().trimmed();
    if (newName != name) { s->name = newName; m_scene->renameSymbolReferences(name, newName); }
    m_scene->notifyAutomationChanged();
    return sinkInfo(*s);
}

// A sequence's settings, without sending its operations again
QJsonValue ApiServer::sequenceSet(const QJsonObject& p, Call&) {
    requireEditable();
    const QString name = text(p, "name");
    Sequence* q = nullptr;
    for (const auto& [id, s] : m_scene->allSequences()) if (s.name == name) q = m_scene->getSequence(id);
    if (!q) fail("not_found", QString("there is no sequence \"%1\"").arg(name));
    if (given(p, "loop")) q->loop = flag(p, "loop", false);
    if (p.contains("enable")) q->enableCondition = p.value("enable").toString().trimmed();
    if (p.contains("start")) q->startCondition = p.value("start").toString().trimmed();
    const QString newName = renamed(*m_scene, p, q->name, q->id);
    if (newName != name) { q->name = newName; m_scene->renameSymbolReferences(name, newName); }
    m_scene->notifyAutomationChanged();
    return sequenceInfo(*q);
}

// A pose taught on a part: MoveL / moveToPose go there relative to the part
// wherever it is at run time (or a copy of it that a sensor sees)
QJsonValue ApiServer::poseTeachOnPart(const QJsonObject& p, Call&) {
    requireEditable();
    const QString name = text(p, "name");
    const Robot r = robotParam(p, false);
    const int tool = toolParam(p, r);
    const int part = objectParam("part", text(p, "part"));
    if (kin::chainTo(*m_scene, tool).empty()) fail("bad_request", "no actuated joints move that tool");
    int existing = -1;
    for (const auto& [id, q] : m_scene->allPoses()) if (q.name == name) existing = id;
    if (existing != -1 && !flag(p, "replace", false))
        fail("bad_request", QString("there is a pose \"%1\" already (\"replace\": true to change it)").arg(name));
    Pose pose;
    pose.name = name;
    kin::teachOnPart(*m_scene, &pose, tool, part);
    if (existing != -1) {
        Pose* old = m_scene->getPose(existing);
        pose.id = old->id;
        *old = pose;
        m_scene->notifyAutomationChanged();
        return poseInfo(*old);
    }
    m_scene->addPose(pose);
    for (const auto& [id, q] : m_scene->allPoses()) if (q.name == name) return poseInfo(q);
    return poseInfo(pose);
}

// Initial joint values: where joints start on Play and come back to on Reset
QJsonValue ApiServer::jointsStoreInit(const QJsonObject& p, Call&) {
    requireEditable();
    const Robot r = robotParam(p, false);
    QJsonObject out;
    for (auto& [jid, j] : m_scene->allJoints()) {
        if (r.root != -1 && !inSubtree(*m_scene, r.root, j.childBodyId)) continue;
        Joint* jj = m_scene->getJoint(jid);
        jj->initialAngle = jj->currentValue;
        const Motor* m = m_scene->motorForJoint(jid);
        out[m ? m->name : jj->name] = toApi(*jj, jj->initialAngle);
    }
    m_scene->notifyAutomationChanged();
    return QJsonObject{{"initial", out}};
}

QJsonValue ApiServer::jointsToInit(const QJsonObject& p, Call&) {
    requireEditable();
    const Robot r = robotParam(p, false);
    QJsonObject out;
    for (auto& [jid, j] : m_scene->allJoints()) {
        if (r.root != -1 && !inSubtree(*m_scene, r.root, j.childBodyId)) continue;
        Joint* jj = m_scene->getJoint(jid);
        jj->currentValue = jj->initialAngle;
        const Motor* m = m_scene->motorForJoint(jid);
        out[m ? m->name : jj->name] = toApi(*jj, jj->currentValue);
    }
    m_scene->notifyJointsMoved();
    return QJsonObject{{"joints", out}};
}

// ── Assembly mates ───────────────────────────────────────────────────────────

namespace {
MateFeature::Kind kindParam(const QString& k) {
    const QString n = k.toLower();
    if (n == "plane" || n == "face") return MateFeature::Kind::Plane;
    if (n == "axis" || n == "cylinder" || n == "line") return MateFeature::Kind::Axis;
    if (n == "circle" || n == "edge") return MateFeature::Kind::Circle;
    if (n == "point") return MateFeature::Kind::Point;
    fail("bad_request", QString("a feature's \"kind\" is plane, axis, circle or point (not \"%1\")").arg(k));
}
MateType mateTypeParam(const QString& t) {
    const QString n = t.toLower();
    if (n == "flush") return MateType::Flush;
    if (n == "concentric") return MateType::Concentric;
    if (n == "insert") return MateType::Insert;
    if (n == "coincident") return MateType::Coincident;
    if (n == "parallel") return MateType::Parallel;
    if (n == "perpendicular") return MateType::Perpendicular;
    fail("bad_request", "\"type\" is flush, concentric, insert, coincident, parallel or perpendicular");
}
} // namespace

MateFeature ApiServer::featureParam(const QJsonObject& p, const QString& key) {
    const QJsonValue v = p.value(key);
    if (!v.isObject()) fail("bad_request", QString("\"%1\" must be {object, kind, point, direction?} (mm, world unless frame)").arg(key));
    const QJsonObject f = v.toObject();
    const int obj = objectParam("object", text(f, "object"));
    const MateFeature::Kind kind = kindParam(text(f, "kind"));
    const QMatrix4x4 frame = frameParam(f, "frame", -1, "world");
    if (!given(f, "point")) fail("bad_request", QString("\"%1\" needs a \"point\" (object.features gives them)").arg(key));
    const QVector3D point = frame.map(readVec(f, "point") / float(kMm));
    QVector3D dir;
    if (kind != MateFeature::Kind::Point) {
        if (!given(f, "direction")) fail("bad_request", QString("\"%1\" needs a \"direction\" (a plane's normal, an axis)").arg(key));
        dir = frame.mapVector(readVec(f, "direction")).normalized();
        if (dir.isNull()) fail("bad_request", "\"direction\" must not be 0");
    }
    return assembly::fromWorld(*m_scene, obj, kind, point, dir, float(number(f, "radius", 0) / kMm));
}

QJsonObject ApiServer::mateJson(const Mate& m) const {
    auto feature = [this](const MateFeature& f) {
        const assembly::WorldFeature w = assembly::toWorld(*m_scene, f);
        QJsonObject o{{"object", m_scene->getObject(f.objectId) ? QJsonValue(pathOf(*m_scene, f.objectId)) : QJsonValue()},
                      {"kind", QString(mateFeatureKindName(f.kind)).toLower()}, {"point", vecJson(w.point)}};
        if (f.hasDirection()) o["direction"] = vecJson(w.direction, 1);
        return o;
    };
    const assembly::Residual r = assembly::residual(*m_scene, m);
    return QJsonObject{{"name", m.name}, {"type", QString(mateTypeName(m.type)).toLower()},
                       {"moving", feature(m.moving)}, {"fixed", feature(m.fixed)}, {"aligned", m.aligned},
                       {"offset", roundMm(m.offset * kMm)}, {"enabled", m.enabled},
                       {"satisfied", r.satisfied()}, {"description", assembly::describe(*m_scene, m)}};
}

int ApiServer::mateParam(const QJsonObject& p) const {
    const QString name = text(p, "mate");
    for (const auto& [id, m] : m_scene->allMates()) if (m.name == name) return id;
    fail("not_found", QString("there is no mate \"%1\"").arg(name));
}

QJsonValue ApiServer::mateAdd(const QJsonObject& p, Call&) {
    requireEditable();
    Mate m;
    m.moving = featureParam(p, "moving");
    m.fixed = featureParam(p, "fixed");
    const std::vector<MateType> types = assembly::typesFor(m.moving.kind, m.fixed.kind);
    if (types.empty()) fail("bad_request", "these two features can't be mated");
    m.type = given(p, "type") ? mateTypeParam(text(p, "type")) : types.front();
    if (std::find(types.begin(), types.end(), m.type) == types.end()) {
        QStringList ok;
        for (MateType t : types) ok << QString(mateTypeName(t)).toLower();
        fail("bad_request", QString("a %1 can't take these features; they take %2").arg(QString(mateTypeName(m.type)).toLower(), ok.join(", ")));
    }
    m.name = given(p, "name") ? text(p, "name") : assembly::nextName(*m_scene);
    for (const auto& [id, o] : m_scene->allMates()) if (o.name == m.name) fail("bad_request", QString("there is a mate \"%1\" already").arg(m.name));
    QString why;
    if (assembly::movingBody(*m_scene, m, &why) == -1) fail("bad_request", why.isEmpty() ? QString("nothing can move") : why);
    m.aligned = given(p, "aligned") ? flag(p, "aligned", false) : assembly::defaultAlignment(*m_scene, m);
    m.offset = float(number(p, "offset", 0) / kMm);
    const int id = m_scene->addMate(m);
    const assembly::SolveResult r = assembly::solve(*m_scene);
    QJsonObject o = mateJson(*m_scene->getMate(id));
    if (!r.ok()) o["problems"] = QJsonArray::fromStringList(r.problems);
    return o;
}

QJsonValue ApiServer::mateList(const QJsonObject&, Call&) {
    QJsonArray out;
    for (const auto& [id, m] : m_scene->allMates()) out.append(mateJson(m));
    return out;
}

QJsonValue ApiServer::mateSet(const QJsonObject& p, Call&) {
    requireEditable();
    Mate* m = m_scene->getMate(mateParam(p));
    if (given(p, "type")) {
        const MateType t = mateTypeParam(text(p, "type"));
        const std::vector<MateType> types = assembly::typesFor(m->moving.kind, m->fixed.kind);
        if (std::find(types.begin(), types.end(), t) == types.end()) fail("bad_request", "these features can't take that type");
        m->type = t;
    }
    if (given(p, "aligned")) m->aligned = flag(p, "aligned", false);
    if (given(p, "offset")) m->offset = float(number(p, "offset", 0) / kMm);
    if (given(p, "enabled")) m->enabled = flag(p, "enabled", true);
    if (given(p, "rename")) m->name = text(p, "rename");
    const int id = m->id;
    const assembly::SolveResult r = assembly::solve(*m_scene);
    m_scene->notifyAutomationChanged();
    QJsonObject o = mateJson(*m_scene->getMate(id));
    if (!r.ok()) o["problems"] = QJsonArray::fromStringList(r.problems);
    return o;
}

QJsonValue ApiServer::mateRemove(const QJsonObject& p, Call&) {
    requireEditable();
    m_scene->removeMate(mateParam(p));
    return QJsonObject{{"removed", true}};
}

QJsonValue ApiServer::assemblySolve(const QJsonObject&, Call&) {
    requireEditable();
    const assembly::SolveResult r = assembly::solve(*m_scene);
    QJsonArray moved;
    for (int id : r.moved) moved.append(pathOf(*m_scene, id));
    return QJsonObject{{"ok", r.ok()}, {"moved", moved}, {"problems", QJsonArray::fromStringList(r.problems)},
                       {"iterations", r.iterations}};
}

// ── Looking and measuring ────────────────────────────────────────────────────

QJsonValue ApiServer::sceneRaycast(const QJsonObject& p, Call&) {
    if (!given(p, "from") || !given(p, "direction")) fail("bad_request", "give \"from\" (mm) and \"direction\"");
    const QMatrix4x4 frame = frameParam(p, "frame", -1, "world");
    const QVector3D from = frame.map(readVec(p, "from") / float(kMm));
    const QVector3D dir = frame.mapVector(readVec(p, "direction")).normalized();
    if (dir.isNull()) fail("bad_request", "\"direction\" must not be 0");
    const float maxT = given(p, "range") ? float(number(p, "range", 0) / kMm) : std::numeric_limits<float>::max();
    const int ignore = given(p, "ignore") ? objectParam("object", text(p, "ignore")) : -1;
    const scenequery::RayHit h = scenequery::rayCast(*m_scene, from, dir, maxT, [&](int id) {
        if (ignore == -1) return true;
        return !inSubtree(*m_scene, ignore, id);
    });
    if (!h.hit()) return QJsonObject{{"hit", false}};
    return QJsonObject{{"hit", true}, {"object", pathOf(*m_scene, h.objectId)}, {"id", h.objectId},
                       {"distance", roundMm(double(h.t) * kMm)}, {"point", vecJson(from + dir * h.t)}};
}

// Two things in the world: objects (their frames' origins and boxes) or points
QJsonValue ApiServer::measureDistance(const QJsonObject& p, Call&) {
    struct Thing { QVector3D at; bool object = false; QVector3D lo, hi; };
    auto read = [&](const QString& key) {
        Thing t;
        const QJsonValue v = p.value(key);
        if (v.isString()) {
            const int id = objectParam("object", v.toString());
            t.object = true;
            t.at = m_scene->worldTransform(id).column(3).toVector3D();
            const scenequery::Obb b = scenequery::worldBox(*m_scene, id);
            QVector3D ext;
            for (int i = 0; i < 3; ++i)
                ext += QVector3D(std::fabs(b.axis[i].x()), std::fabs(b.axis[i].y()), std::fabs(b.axis[i].z())) * b.half[i];
            t.lo = b.center - ext;
            t.hi = b.center + ext;
        } else if (v.isObject() || v.isArray()) {
            t.at = readVec(p, key) / float(kMm);
        } else {
            fail("bad_request", QString("\"%1\" is an object (name, path, #id) or a point {x, y, z} in mm").arg(key));
        }
        return t;
    };
    const Thing a = read("a"), b = read("b");
    const QVector3D d = b.at - a.at;
    QJsonObject o{{"distance", roundMm(double(d.length()) * kMm)}, {"delta", vecJson(d)}};
    if (a.object && b.object) {
        // Gap between the axis-aligned world boxes (0 when they overlap)
        QVector3D gap;
        for (int i = 0; i < 3; ++i) gap[i] = std::max({0.0f, b.lo[i] - a.hi[i], a.lo[i] - b.hi[i]});
        o["boxGap"] = roundMm(double(gap.length()) * kMm);
        o["boxesOverlap"] = gap.isNull();
    }
    return o;
}

QJsonValue ApiServer::objectShowAll(const QJsonObject& p, Call&) {
    requireEditable();
    const int under = given(p, "under") ? objectParam("object", text(p, "under")) : -1;
    int n = 0;
    for (const auto& [id, o] : m_scene->allObjects()) {
        if (!o.hidden || o.copyOf != -1) continue;
        if (under != -1 && !inSubtree(*m_scene, under, id)) continue;
        m_scene->setHidden(id, false);
        ++n;
    }
    return QJsonObject{{"shown", n}};
}

// ── Export, templates, components ────────────────────────────────────────────

QJsonValue ApiServer::sceneExport(const QJsonObject& p, Call&) {
    const QString path = text(p, "path");
    QString format = text(p, "format", false).toLower();
    if (format.isEmpty()) format = path.endsWith(".urdf", Qt::CaseInsensitive) ? "urdf" : path.endsWith(".xml", Qt::CaseInsensitive) ? "mjcf" : "";
    if (format != "urdf" && format != "mjcf") fail("bad_request", "\"format\" is \"urdf\" or \"mjcf\" (or end the path in .urdf / .xml)");
    if (!QFileInfo(QFileInfo(path).absolutePath()).isDir()) fail("not_found", "there is no folder " + QFileInfo(path).absolutePath());
    const robotio::Result r = format == "mjcf" ? robotio::exportMjcf(*m_scene, path) : robotio::exportUrdf(*m_scene, path);
    if (!r.ok) fail("bad_request", "export failed: " + r.error);
    return QJsonObject{{"path", QFileInfo(path).absoluteFilePath()}, {"format", format}, {"meshFiles", r.files},
                       {"warnings", QJsonArray::fromStringList(r.warnings)}};
}

QJsonValue ApiServer::templateOpen(const QJsonObject& p, Call& c) {
    const QString name = text(p, "template");
    const catalog::Entry* e = catalog::findTemplate(name);
    if (!e) fail("not_found", QString("there is no template \"%1\" (template.list)").arg(name));
    if (m_unsaved && m_unsaved() && !flag(p, "discard", false))
        fail("unsaved", "the open project has unsaved changes: save them (scene.save) or pass \"discard\": true");
    {
        SceneGraph probe;
        if (!ProjectSerializer::load(probe, e->path)) fail("bad_request", "the template can't be read");
    }
    m_sim->reset();
    ProjectSerializer::load(*m_scene, e->path);
    m_projectPath.clear();   // a template is not a file of the user's: scene.save needs a path
    emit projectReplaced({});
    QJsonObject info = sceneInfo(p, c).toObject();
    info["template"] = e->name;
    return info;
}

QJsonValue ApiServer::componentInsert(const QJsonObject& p, Call&) {
    requireEditable();
    const QString name = text(p, "component");
    const catalog::Entry* e = catalog::findComponent(name);
    if (!e) fail("not_found", QString("there is no component \"%1\" (component.list)").arg(name));
    const int parent = objectOrNull(p, "parent");
    SceneGraph component;
    if (!ProjectSerializer::load(component, e->path)) fail("bad_request", "the component can't be read");
    const std::vector<int> roots = mergeScene(*m_scene, component, parent);
    if (roots.empty()) fail("bad_request", "the component is empty");
    for (int r : roots) if (given(p, "position")) applyObject(r, QJsonObject{{"position", p.value("position")},
                                                                              {"frame", p.value("frame")}}, false);
    QJsonObject o = objectInfo(roots.front());
    o["component"] = e->name;
    return o;
}

// ── Selection ────────────────────────────────────────────────────────────────

QJsonValue ApiServer::selectionGet(const QJsonObject&, Call&) {
    const int id = m_scene->selectedObjectId();
    if (!m_scene->getObject(id)) return QJsonObject{{"object", QJsonValue()}};
    return QJsonObject{{"object", objectInfo(id)}};
}

QJsonValue ApiServer::selectionSet(const QJsonObject& p, Call& c) {
    const int id = objectOrNull(p, "object");
    m_scene->selectObject(id);
    return selectionGet(p, c);
}
