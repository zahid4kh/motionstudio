// The API's read side for automation and runtime: full definitions
// (automation.list / .get), expressions, sequence and runtime status, sensor
// readings, single steps, the recorded timeline, interference, and the
// shipped catalog (templates, components, help).
#include "ApiCommon.h"
#include "../automation/Sensors.h"
#include "../core/Catalog.h"
#include "../physics/SimulationEngine.h"
#include <QJsonArray>
#include <algorithm>
#include <cmath>

using namespace apicommon;

namespace {

QString lower(const QString& s) { return s.toLower(); }

QString opStateName(AutomationEngine::OpState s) {
    switch (s) {
        case AutomationEngine::OpState::Waiting: return "waiting";
        case AutomationEngine::OpState::Running: return "running";
        case AutomationEngine::OpState::Done:    return "done";
    }
    return "waiting";
}

QString seqStateName(AutomationEngine::SeqState s) {
    switch (s) {
        case AutomationEngine::SeqState::Idle:     return "idle";
        case AutomationEngine::SeqState::Running:  return "running";
        case AutomationEngine::SeqState::Finished: return "finished";
    }
    return "idle";
}

QJsonValue timeOrNull(double t) { return t < 0 ? QJsonValue() : QJsonValue(std::round(t * 1000) / 1000); }

} // namespace

// ── Definitions ──────────────────────────────────────────────────────────────

QJsonObject ApiServer::signalJson(const Signal& s) const {
    if (s.kind == SignalKind::Sensor) {
        QJsonObject o = sensorJson(s.sensor);
        o["name"] = s.name;
        o["kind"] = "sensor";
        o["signal"] = lower(signalTypeName(s.type));
        if (!s.description.isEmpty()) o["description"] = s.description;
        const QString problem = sensors::problem(*m_scene, s.sensor);
        if (!problem.isEmpty()) o["problem"] = problem;
        return o;
    }
    QJsonObject o{{"name", s.name}, {"kind", lower(signalKindName(s.kind))}, {"type", lower(signalTypeName(s.type))},
                  {"value", s.initialValue}};
    if (!s.expression.isEmpty()) o["expression"] = s.expression;
    if (!s.description.isEmpty()) o["description"] = s.description;
    if (s.ioAddress >= 0) o["address"] = s.ioAddress;
    return o;
}

QJsonObject ApiServer::poseInfo(const Pose& p) const {
    QJsonObject joints;
    for (const auto& [jid, v] : p.jointValues) {
        const Joint* j = m_scene->getJoint(jid);
        if (!j) continue;
        const Motor* m = m_scene->motorForJoint(jid);
        joints[m ? m->name : j->name] = toApi(*j, v);
    }
    QJsonObject o{{"name", p.name}, {"joints", joints}};
    if (p.isRelative()) {
        o["taughtOnPart"] = m_scene->getObject(p.frameId) ? QJsonValue(pathOf(*m_scene, p.frameId)) : QJsonValue();
        o["tool"] = m_scene->getObject(p.toolId) ? QJsonValue(pathOf(*m_scene, p.toolId)) : QJsonValue();
    }
    return o;
}

QJsonObject ApiServer::sourceInfo(const PartSource& s) const {
    QJsonObject o{{"name", s.name},
                  {"template", m_scene->getObject(s.templateId) ? QJsonValue(pathOf(*m_scene, s.templateId)) : QJsonValue()},
                  {"mode", s.mode == SourceMode::Trigger ? "trigger" : "interval"}, {"max", s.maxCount},
                  {"whenClear", s.whenClear}};
    if (s.mode == SourceMode::Trigger) o["trigger"] = s.trigger; else o["interval"] = s.interval;
    if (!s.enable.isEmpty()) o["enable"] = s.enable;
    return o;
}

QJsonObject ApiServer::sinkInfo(const PartSink& s) const {
    QJsonObject o = sensorJson(s.zone);
    o.remove("detects");
    o.remove("type");
    o["name"] = s.name;
    if (const PartSource* src = m_scene->getSource(s.sourceId)) o["source"] = src->name;
    if (!s.enable.isEmpty()) o["enable"] = s.enable;
    return o;
}

QJsonObject ApiServer::motionInfo(int id) const {
    if (const MotionClip* m = m_scene->getMotion(id)) {
        QJsonObject o{{"name", m->name}, {"kind", "recorded"},
                      {"robot", m_scene->getObject(m->robotId) ? QJsonValue(pathOf(*m_scene, m->robotId)) : QJsonValue()}};
        if (m->take) {
            o["duration"] = std::round(m->take->duration() * 1000) / 1000;
            o["frames"] = int(m->take->rows.size());
            o["columns"] = QJsonArray::fromStringList(m->take->columns);
        }
        return o;
    }
    if (const LearnedMotion* l = m_scene->getLearned(id)) {
        QJsonObject o{{"name", l->name}, {"kind", "learned"},
                      {"robot", m_scene->getObject(l->robotId) ? QJsonValue(pathOf(*m_scene, l->robotId)) : QJsonValue()}};
        if (l->model) {
            QJsonArray clips;
            for (int i = 0; i < l->model->clips.size(); ++i)
                clips.append(QJsonObject{{"name", l->model->clips[i]},
                                         {"duration", i < int(l->model->durations.size()) ? l->model->durations[size_t(i)] : 0.0}});
            o["clips"] = clips;
            o["joints"] = QJsonArray::fromStringList(l->model->joints);
        }
        return o;
    }
    return {};
}

QJsonObject ApiServer::sequenceInfo(const Sequence& q) const {
    QJsonArray ops;
    for (const Operation& op : q.operations) ops.append(operationJson(op, q));
    QJsonObject o{{"name", q.name}, {"loop", q.loop}, {"operations", ops}};
    if (!q.enableCondition.isEmpty()) o["enable"] = q.enableCondition;
    if (!q.startCondition.isEmpty()) o["start"] = q.startCondition;
    return o;
}

// Everything the automation is made of, in full
QJsonValue ApiServer::automationList(const QJsonObject& p, Call&) {
    const QString only = text(p, "kind", false).toLower();
    static const QStringList kinds{"signals", "sensors", "poses", "sequences", "sources", "sinks", "motions"};
    if (!only.isEmpty() && !kinds.contains(only))
        fail("bad_request", "\"kind\" is one of " + kinds.join(", "));
    auto want = [&](const QString& k) { return only.isEmpty() || only == k; };
    auto byName = [](QJsonArray a) {
        QList<QJsonValue> l(a.begin(), a.end());
        std::sort(l.begin(), l.end(), [](const QJsonValue& x, const QJsonValue& y) {
            return x.toObject().value("name").toString() < y.toObject().value("name").toString(); });
        QJsonArray out;
        for (const QJsonValue& v : l) out.append(v);
        return out;
    };
    QJsonObject out;
    QJsonArray sigs, sens, poses, seqs, srcs, sinks, motions;
    for (const auto& [id, s] : m_scene->allSignals()) (s.kind == SignalKind::Sensor ? sens : sigs).append(signalJson(s));
    for (const auto& [id, q] : m_scene->allPoses()) poses.append(poseInfo(q));
    for (const auto& [id, q] : m_scene->allSequences()) seqs.append(sequenceInfo(q));
    for (const auto& [id, q] : m_scene->allSources()) srcs.append(sourceInfo(q));
    for (const auto& [id, q] : m_scene->allSinks()) sinks.append(sinkInfo(q));
    for (const auto& [id, q] : m_scene->allMotions()) motions.append(motionInfo(id));
    for (const auto& [id, q] : m_scene->allLearned()) motions.append(motionInfo(id));
    if (want("signals")) out["signals"] = byName(sigs);
    if (want("sensors")) out["sensors"] = byName(sens);
    if (want("poses")) out["poses"] = byName(poses);
    if (want("sequences")) out["sequences"] = byName(seqs);
    if (want("sources")) out["sources"] = byName(srcs);
    if (want("sinks")) out["sinks"] = byName(sinks);
    if (want("motions")) out["motions"] = byName(motions);
    return out;
}

// One definition by name, whatever it is
QJsonValue ApiServer::automationGet(const QJsonObject& p, Call&) {
    const QString name = text(p, "name");
    auto tagged = [](QJsonObject o, const QString& kind) { if (!o.contains("kind") || kind != "signal") o["is"] = kind; return o; };
    for (const auto& [id, s] : m_scene->allSignals())
        if (s.name == name) return tagged(signalJson(s), s.kind == SignalKind::Sensor ? "sensor" : "signal");
    for (const auto& [id, q] : m_scene->allSequences()) if (q.name == name) return tagged(sequenceInfo(q), "sequence");
    for (const auto& [id, q] : m_scene->allPoses()) if (q.name == name) return tagged(poseInfo(q), "pose");
    for (const auto& [id, q] : m_scene->allSources()) if (q.name == name) return tagged(sourceInfo(q), "source");
    for (const auto& [id, q] : m_scene->allSinks()) if (q.name == name) return tagged(sinkInfo(q), "sink");
    for (const auto& [id, q] : m_scene->allMotions()) if (q.name == name) return tagged(motionInfo(id), "motion");
    for (const auto& [id, q] : m_scene->allLearned()) if (q.name == name) return tagged(motionInfo(id), "motion");
    for (const auto& [id, m] : m_scene->allMotors())
        if (m.name == name) {
            const Joint* j = m_scene->getJoint(m.jointId);
            QJsonObject o = j ? jointInfo(m.jointId, QMatrix4x4()) : QJsonObject{};
            o["is"] = "actuator";
            return o;
        }
    fail("not_found", QString("there is no signal, sensor, sequence, pose, source, sink, motion or actuator \"%1\"").arg(name));
}

// ── Expressions ──────────────────────────────────────────────────────────────

QJsonValue ApiServer::exprCheck(const QJsonObject& p, Call&) {
    const QString source = text(p, "text");
    const bool assignments = flag(p, "assignments", false);
    const QString err = assignments ? AutomationEngine::validateAssignments(*m_scene, source)
                                    : AutomationEngine::validateExpression(*m_scene, source);
    QJsonObject o{{"ok", err.isEmpty()}, {"identifiers", QJsonArray::fromStringList(expr::identifiers(source))}};
    if (!err.isEmpty()) o["error"] = err;
    return o;
}

QJsonValue ApiServer::exprSymbols(const QJsonObject& p, Call&) {
    const QString pattern = text(p, "name", false);
    const QRegularExpression re = pattern.isEmpty() ? QRegularExpression()
        : QRegularExpression(QRegularExpression::wildcardToRegularExpression(pattern, QRegularExpression::UnanchoredWildcardConversion),
                             QRegularExpression::CaseInsensitiveOption);
    QJsonArray out;
    for (const AutomationEngine::Symbol& s : AutomationEngine::buildSymbols(*m_scene)) {
        if (!pattern.isEmpty() && !re.match(s.name).hasMatch()) continue;
        const char* kind = s.kind == AutomationEngine::SymbolKind::Signal ? "signal"
                         : s.kind == AutomationEngine::SymbolKind::Actuator ? "actuator"
                         : s.kind == AutomationEngine::SymbolKind::Sequence ? "sequence" : "flow";
        QJsonObject o{{"name", s.name}, {"kind", kind}, {"writable", s.writable},
                      {"type", s.isBool ? QString("bool") : lower(signalTypeName(s.type))}};
        if (!s.help.isEmpty()) o["help"] = s.help;
        out.append(o);
    }
    return out;
}

QJsonValue ApiServer::exprFunctions(const QJsonObject&, Call&) {
    return QJsonObject{{"functions", QJsonArray::fromStringList(expr::functionNames())},
                       {"notes", "Every value is a number (true = 1). Trig functions take degrees. Operators: + - * / % "
                                 "== != < <= > >= && || ! and ?: ; rising(x) / falling(x) compare with the previous scan."}};
}

QJsonValue ApiServer::exprEval(const QJsonObject& p, Call&) {
    const QString source = text(p, "text");
    AutomationEngine* a = m_sim->automation();
    if (!a->isActive())
        fail("not_running", "expressions are evaluated on the running automation: start it (sim.play or sim.step) first");
    expr::Expression e;
    QString err;
    if (!a->compileExpression(source, e, &err)) fail("bad_request", err);
    return QJsonObject{{"value", a->evaluate(e)}, {"time", a->time()}};
}

// ── Runtime ──────────────────────────────────────────────────────────────────

QJsonValue ApiServer::sequenceStatus(const QJsonObject& p, Call&) {
    const QString name = text(p, "name");
    const Sequence* seq = nullptr;
    for (const auto& [id, q] : m_scene->allSequences()) if (q.name == name) seq = &q;
    if (!seq) fail("not_found", QString("there is no sequence \"%1\"").arg(name));
    AutomationEngine* a = m_sim->automation();
    const bool active = a->isActive();
    QJsonObject o{{"name", seq->name}, {"active", active}};
    QJsonArray ops;
    if (active) {
        const AutomationEngine::SeqStatus st = a->seqStatus(seq->id);
        o["state"] = seqStateName(st.state);
        o["enabled"] = st.enabled;
        o["cycles"] = st.cycles;
        o["cycleStart"] = timeOrNull(st.cycleStart);
        o["lastCycleTime"] = std::round(st.lastCycleTime * 1000) / 1000;
        if (!st.detail.isEmpty()) o["detail"] = st.detail;
        // The conditions it waits on, so a caller can see what to set
        if (!seq->startCondition.isEmpty()) o["startCondition"] = seq->startCondition;
        if (!seq->enableCondition.isEmpty()) o["enableCondition"] = seq->enableCondition;
        QJsonArray path;
        for (int opId : st.criticalPath)
            for (const Operation& op : seq->operations) if (op.id == opId) path.append(op.name);
        o["criticalPath"] = path;
        o["criticalBusy"] = std::round(st.criticalBusy * 1000) / 1000;
    } else {
        o["state"] = "idle";
    }
    for (size_t i = 0; i < seq->operations.size(); ++i) {
        const Operation& op = seq->operations[i];
        QJsonObject j{{"index", int(i)}, {"name", op.name}, {"type", lowerFirst(operationTypeName(op.type))}};
        if (active) {
            const AutomationEngine::OpStatus s = a->opStatus(seq->id, op.id);
            j["state"] = opStateName(s.state);
            if (!s.detail.isEmpty()) j["detail"] = s.detail;
            j["start"] = timeOrNull(s.startTime);
            j["end"] = timeOrNull(s.endTime);
            if (s.prevStart >= 0) { j["lastStart"] = timeOrNull(s.prevStart); j["lastEnd"] = timeOrNull(s.prevEnd); }
            if (s.state == AutomationEngine::OpState::Running) j["progress"] = std::round(s.progress * 1000) / 1000;
        }
        ops.append(j);
    }
    o["operations"] = ops;
    return o;
}

QJsonValue ApiServer::runtimeStatus(const QJsonObject&, Call&) {
    AutomationEngine* a = m_sim->automation();
    QJsonObject o{{"active", m_sim->isActive()}, {"running", m_sim->isRunning()},
                  {"time", a->isActive() ? a->time() : 0.0}, {"speed", m_sim->speedFactor()}};
    if (!a->isActive()) return o;
    o["operations"] = QJsonArray::fromStringList(a->activeOperationLabels());
    o["warnings"] = QJsonArray::fromStringList(a->warnings());
    QJsonArray held, moving, sources, sinks, seqs;
    for (int part : a->heldObjects())
        held.append(QJsonObject{{"part", pathOf(*m_scene, part)}, {"gripper", pathOf(*m_scene, a->holderOf(part))}});
    for (int mid : a->movingMotors()) if (const Motor* m = m_scene->getMotor(mid)) moving.append(m->name);
    for (const auto& [id, s] : m_scene->allSources()) sources.append(QJsonObject{{"name", s.name}, {"count", a->sourceCount(id)}});
    for (const auto& [id, s] : m_scene->allSinks()) sinks.append(QJsonObject{{"name", s.name}, {"count", a->sinkCount(id)}});
    for (const auto& [id, q] : m_scene->allSequences()) {
        const AutomationEngine::SeqStatus st = a->seqStatus(id);
        seqs.append(QJsonObject{{"name", q.name}, {"state", seqStateName(st.state)}, {"cycles", st.cycles},
                                {"lastCycleTime", std::round(st.lastCycleTime * 1000) / 1000}});
    }
    o["held"] = held;
    o["moving"] = moving;
    o["sources"] = sources;
    o["sinks"] = sinks;
    o["sequences"] = seqs;
    return o;
}

QJsonValue ApiServer::sensorRead(const QJsonObject& p, Call&) {
    const QString name = text(p, "name");
    const Signal* sig = nullptr;
    for (const auto& [id, s] : m_scene->allSignals()) if (s.name == name && s.kind == SignalKind::Sensor) sig = &s;
    if (!sig) fail("not_found", QString("there is no sensor \"%1\"").arg(name));
    const QString problem = sensors::problem(*m_scene, sig->sensor);
    if (!problem.isEmpty()) fail("bad_request", QString("%1 can't read: %2").arg(name, problem));
    const sensors::Reading r = sensors::read(*m_scene, sig->sensor);
    QJsonObject o{{"name", name}, {"type", sensorTypeName(sig->sensor.type).toLower()}, {"active", r.active},
                  {"object", r.objectId >= 0 && m_scene->getObject(r.objectId) ? QJsonValue(pathOf(*m_scene, r.objectId)) : QJsonValue()}};
    if (sensorIsRay(sig->sensor.type)) o["distance"] = roundMm(double(r.distance) * kMm);
    if (sig->sensor.type == SensorType::Position && r.objectId >= 0) {
        double pose[sensors::kPositionFieldCount];
        sensors::partPose(*m_scene, sig->sensor, r.objectId, pose);
        QJsonObject po;
        for (int i = 0; i < sensors::kPositionFieldCount; ++i)
            po[sensors::kPositionFields[i]] = i < 3 ? roundMm(pose[i] * kMm) : round6(pose[i]);
        o["pose"] = po;
    }
    return o;
}

QJsonValue ApiServer::simStep(const QJsonObject& p, Call& c) {
    const int count = int(number(p, "count", 1));
    if (count < 1 || count > 10000) fail("bad_request", "\"count\" is 1 … 10000 scans");
    if (!m_sim->isActive()) {
        const QStringList errs = AutomationEngine::validateAll(*m_scene);
        if (!errs.isEmpty()) fail("simulation", "the simulation can't start: " + errs.join("; "));
    }
    if (m_sim->isRunning()) m_sim->pause();
    for (int i = 0; i < count; ++i) {
        m_sim->step();
        if (!m_sim->isActive()) fail("simulation", "the simulation can't start");
    }
    return simState(p, c);
}

// ── Timeline ─────────────────────────────────────────────────────────────────

QJsonValue ApiServer::timelineInfo(const QJsonObject&, Call&) {
    const Recording& rec = m_sim->recording();
    QJsonObject o{{"frames", rec.frames()}, {"duration", std::round(rec.duration() * 1000) / 1000},
                  {"scrubbing", m_sim->isScrubbing()}, {"active", m_sim->isActive()}};
    if (rec.frames() > 0) {
        o["frame"] = m_sim->viewFrame();
        o["time"] = std::round(rec.time(m_sim->viewFrame()) * 1000) / 1000;
    }
    return o;
}

QJsonValue ApiServer::timelineSeek(const QJsonObject& p, Call& c) {
    const Recording& rec = m_sim->recording();
    if (!m_sim->isActive() || rec.frames() == 0) fail("not_running", "there is no recording: run the simulation first");
    if (flag(p, "live", false)) {
        m_sim->seekLive();
        return timelineInfo(p, c);
    }
    int frame;
    if (given(p, "frame")) frame = int(number(p, "frame", 0));
    else if (given(p, "time")) frame = rec.frameAt(number(p, "time", 0));
    else fail("bad_request", "give \"time\" (s), \"frame\" or \"live\": true");
    if (frame < 0 || frame >= rec.frames()) fail("bad_request", QString("frames are 0 … %1").arg(rec.frames() - 1));
    m_sim->seek(frame);
    return timelineInfo(p, c);
}

QJsonValue ApiServer::timelineValues(const QJsonObject& p, Call&) {
    const Recording& rec = m_sim->recording();
    AutomationEngine* a = m_sim->automation();
    if (!a->isActive() || rec.frames() == 0) fail("not_running", "there is no recording: run the simulation first");
    const QJsonValue nv = p.value("names");
    if (!nv.isArray() || nv.toArray().isEmpty()) fail("bad_request", "\"names\" must be a list of symbols (Start, J1.pos …)");
    std::vector<std::pair<QString, int>> wanted;
    for (const QJsonValue& v : nv.toArray()) {
        const int slot = a->slotOf(v.toString());
        if (slot < 0) fail("not_found", QString("there is no symbol \"%1\"").arg(v.toString()));
        wanted.push_back({v.toString(), slot});
    }
    const double from = number(p, "from", 0), to = number(p, "to", rec.duration());
    const double step = number(p, "step", 0);
    const int maxPoints = int(number(p, "maxPoints", 500));
    if (maxPoints < 2 || maxPoints > 20000) fail("bad_request", "\"maxPoints\" is 2 … 20000");
    const int f0 = rec.frameAt(from), f1 = rec.frameAt(to);
    std::vector<int> frames;
    if (step > 0) {
        for (double t = from; t <= to + 1e-9 && int(frames.size()) < maxPoints; t += step) frames.push_back(rec.frameAt(t));
    } else {
        const int n = std::max(1, f1 - f0 + 1);
        const int stride = std::max(1, int(std::ceil(double(n) / maxPoints)));
        for (int f = f0; f <= f1; f += stride) frames.push_back(f);
        if (frames.empty() || frames.back() != f1) frames.push_back(f1);
    }
    QJsonArray times;
    for (int f : frames) times.append(std::round(rec.time(f) * 1000) / 1000);
    QJsonObject values;
    for (const auto& [name, slot] : wanted) {
        QJsonArray vs;
        for (int f : frames) vs.append(rec.value(slot, f));
        values[name] = vs;
    }
    return QJsonObject{{"times", times}, {"values", values}};
}

// ── Interference ─────────────────────────────────────────────────────────────

QJsonValue ApiServer::interferenceEnable(const QJsonObject& p, Call&) {
    const bool on = flag(p, "on", true);
    m_sim->setInterferenceCheck(on);
    return QJsonObject{{"on", on}, {"note", m_sim->isActive() ? "takes effect at the next Play or Step after sim.reset"
                                                              : "takes effect at the next Play or Step"}};
}

QJsonValue ApiServer::interferenceEvents(const QJsonObject&, Call&) {
    const InterferenceChecker& ic = m_sim->interference();
    QJsonArray events, now;
    auto name = [this](int id) { return m_scene->getObject(id) ? QJsonValue(pathOf(*m_scene, id)) : QJsonValue(); };
    for (const auto& e : ic.events())
        events.append(QJsonObject{{"a", name(e.a)}, {"b", name(e.b)}, {"start", std::round(e.start * 1000) / 1000},
                                  {"end", std::round(e.end * 1000) / 1000}, {"ongoing", e.ongoing}});
    for (int id : ic.interfering()) now.append(name(id));
    return QJsonObject{{"on", m_sim->interferenceCheck()}, {"checking", ic.active()}, {"pairs", ic.pairCount()},
                       {"events", events}, {"now", now}};
}

// ── What MotionStudio ships with ─────────────────────────────────────────────

QJsonValue ApiServer::templateList(const QJsonObject&, Call&) {
    QJsonArray out;
    for (const catalog::Entry& e : catalog::templates())
        out.append(QJsonObject{{"id", e.id()}, {"name", e.name}, {"description", QString(e.description).replace('\n', ' ')}});
    return out;
}

QJsonValue ApiServer::componentList(const QJsonObject&, Call&) {
    QJsonArray out;
    for (const catalog::Entry& e : catalog::components())
        out.append(QJsonObject{{"id", e.id()}, {"name", e.name}, {"description", QString(e.description).replace('\n', ' ')}});
    return out;
}

QJsonValue ApiServer::helpTopics(const QJsonObject&, Call&) {
    QJsonArray out;
    for (const catalog::HelpTopic& t : catalog::helpTopics()) out.append(QJsonObject{{"id", t.id}, {"title", t.title}});
    return out;
}

QJsonValue ApiServer::helpGet(const QJsonObject& p, Call&) {
    const QString id = text(p, "topic");
    const QString md = catalog::helpSource(id);
    if (md.isNull()) {
        QStringList ids;
        for (const catalog::HelpTopic& t : catalog::helpTopics()) ids << t.id;
        fail("not_found", QString("there is no help topic \"%1\"; topics: %2").arg(id, ids.join(", ")));
    }
    return QJsonObject{{"topic", id}, {"markdown", md}};
}
