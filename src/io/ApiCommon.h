#pragma once
// Helpers shared by the API server's method files (ApiServer.cpp, ApiScene.cpp)
#include "ApiServer.h"
#include "../scene/SceneGraph.h"
#include "../automation/Expression.h"
#include <QMatrix4x4>
#include <QJsonArray>
#include <QJsonObject>
#include <QStringList>
#include <cmath>
#include <vector>

namespace apicommon {

constexpr double kMm = 1000.0;                 // API lengths are millimetres

struct ApiError {
    QString code, message;
};
[[noreturn]] inline void fail(const QString& code, const QString& message) { throw ApiError{code, message}; }

// Joint values: degrees, or millimetres for prismatic joints
inline double round6(double v) { return std::round(v * 1e6) / 1e6; }
// Lengths kept as float metres, in mm: to 0.1 µm (a float's own precision)
inline double roundMm(double mm) { return std::round(mm * 1e4) / 1e4; }
inline double toApi(const Joint& j, double v)   { return j.type == JointType::Prismatic ? roundMm(v * kMm) : round6(v); }
inline double fromApi(const Joint& j, double v) { return j.type == JointType::Prismatic ? v / kMm : v; }

inline bool inSubtree(const SceneGraph& g, int root, int id) {
    for (const SceneObject* o = g.getObject(id); o; o = g.getObject(o->parentId))
        if (o->id == root) return true;
    return false;
}

inline void collect(const SceneGraph& g, int id, std::vector<int>& out) {
    const SceneObject* o = g.getObject(id);
    if (!o) return;
    out.push_back(id);
    for (int c : o->childIds) collect(g, c, out);
}

inline bool given(const QJsonObject& p, const QString& key) {
    const QJsonValue v = p.value(key);
    return !v.isUndefined() && !v.isNull();
}
inline double number(const QJsonObject& p, const QString& key, double fallback) {
    const QJsonValue v = p.value(key);
    if (v.isUndefined() || v.isNull()) return fallback;
    if (v.isBool()) return v.toBool() ? 1 : 0;
    if (!v.isDouble()) fail("bad_request", QString("\"%1\" must be a number").arg(key));
    return v.toDouble();
}
inline QString text(const QJsonObject& p, const QString& key, bool required = true) {
    const QJsonValue v = p.value(key);
    if ((v.isUndefined() || v.isNull()) && !required) return {};
    if (!v.isString() || v.toString().trimmed().isEmpty())
        fail("bad_request", QString("\"%1\" must be a name").arg(key));
    return v.toString().trimmed();
}
inline bool flag(const QJsonObject& p, const QString& key, bool fallback) {
    const QJsonValue v = p.value(key);
    if (v.isUndefined() || v.isNull()) return fallback;
    if (!v.isBool()) fail("bad_request", QString("\"%1\" must be true or false").arg(key));
    return v.toBool();
}

inline QString listOf(QStringList names, int max = 12) {
    names.sort(Qt::CaseInsensitive);
    if (names.size() > max) { names = names.mid(0, max); names << "…"; }
    return names.join(", ");
}

// ── Shared by the method files: object types, vectors, poses, expressions ──

inline QString typeName(const SceneObject& o) {
    switch (o.type) {
        case PrimitiveType::Cube:     return "box";
        case PrimitiveType::Cylinder: return "cylinder";
        case PrimitiveType::Sphere:   return "sphere";
        case PrimitiveType::Capsule:  return "capsule";
        case PrimitiveType::Basket:   return "basket";
        case PrimitiveType::ImportedMesh: return o.mesh ? "mesh" : "frame";
    }
    return "frame";
}

inline PrimitiveType typeFromName(const QString& name) {
    const QString n = name.toLower();
    if (n == "frame")                  return PrimitiveType::ImportedMesh;
    if (n == "box" || n == "cube")     return PrimitiveType::Cube;
    if (n == "cylinder")               return PrimitiveType::Cylinder;
    if (n == "sphere")                 return PrimitiveType::Sphere;
    if (n == "capsule")                return PrimitiveType::Capsule;
    if (n == "basket")                 return PrimitiveType::Basket;
    fail("bad_request", QString("there is no object type \"%1\"; types: frame, box, cylinder, sphere, capsule, basket").arg(name));
}

inline QJsonObject vecJson(const QVector3D& v, double scale = kMm) {
    auto r = [scale](float x) { return scale == kMm ? roundMm(x * scale) : round6(x * scale); };
    return QJsonObject{{"x", r(v.x())}, {"y", r(v.y())}, {"z", r(v.z())}};
}

// {x, y, z} (missing components are 0) or [x, y, z], as given (no units applied)
inline QVector3D readVec(const QJsonObject& p, const QString& key) {
    const QJsonValue v = p.value(key);
    if (v.isArray()) {
        const QJsonArray a = v.toArray();
        if (a.size() != 3 || !a[0].isDouble() || !a[1].isDouble() || !a[2].isDouble())
            fail("bad_request", QString("\"%1\" must be [x, y, z]").arg(key));
        return QVector3D(float(a[0].toDouble()), float(a[1].toDouble()), float(a[2].toDouble()));
    }
    if (!v.isObject()) fail("bad_request", QString("\"%1\" must be {x, y, z} or [x, y, z]").arg(key));
    const QJsonObject o = v.toObject();
    for (auto it = o.begin(); it != o.end(); ++it)
        if (it.key() != "x" && it.key() != "y" && it.key() != "z")
            fail("bad_request", QString("\"%1\" has no \"%2\": use x, y and z").arg(key, it.key()));
    return QVector3D(float(number(o, "x", 0)), float(number(o, "y", 0)), float(number(o, "z", 0)));
}

inline QMatrix4x4 compose(const QVector3D& position, const QVector3D& eulerDeg) {
    QMatrix4x4 m;
    m.translate(position);
    m.rotate(eulerDeg.x(), 1, 0, 0);
    m.rotate(eulerDeg.y(), 0, 1, 0);
    m.rotate(eulerDeg.z(), 0, 0, 1);
    return m;
}

inline QJsonObject poseJson(const QMatrix4x4& m) {
    const Transform t = SceneGraph::toTransform(m);
    return QJsonObject{{"x", roundMm(t.position.x() * kMm)}, {"y", roundMm(t.position.y() * kMm)},
                       {"z", roundMm(t.position.z() * kMm)}, {"rx", round6(t.rotation.x())},
                       {"ry", round6(t.rotation.y())}, {"rz", round6(t.rotation.z())}};
}

// A pose {x, y, z, rx, ry, rz} (mm, degrees); what is left out keeps `current`
inline QMatrix4x4 readPose(const QJsonObject& p, const QString& key, const QMatrix4x4& current) {
    const QJsonValue v = p.value(key);
    if (!v.isObject()) fail("bad_request", QString("\"%1\" must be {x, y, z, rx, ry, rz} (mm, degrees)").arg(key));
    const QJsonObject o = v.toObject();
    static const QStringList keys{"x", "y", "z", "rx", "ry", "rz"};
    for (auto it = o.begin(); it != o.end(); ++it)
        if (!keys.contains(it.key()))
            fail("bad_request", QString("\"%1\" has no \"%2\": use x, y, z, rx, ry, rz").arg(key, it.key()));
    const Transform t = SceneGraph::toTransform(current);
    const QVector3D pos(float(number(o, "x", t.position.x() * kMm) / kMm), float(number(o, "y", t.position.y() * kMm) / kMm),
                        float(number(o, "z", t.position.z() * kMm) / kMm));
    const QVector3D rot(float(number(o, "rx", t.rotation.x())), float(number(o, "ry", t.rotation.y())),
                        float(number(o, "rz", t.rotation.z())));
    return compose(pos, rot);
}

inline QVector3D columnScale(const QMatrix4x4& m) {
    return QVector3D(m.column(0).toVector3D().length(), m.column(1).toVector3D().length(), m.column(2).toVector3D().length());
}
inline bool uniform(const QVector3D& s) {
    const float lo = std::min({s.x(), s.y(), s.z()}), hi = std::max({s.x(), s.y(), s.z()});
    return hi - lo <= 1e-4f * std::max(1.0f, hi);
}

// A value that is an expression: a number is in API units (× scale to the
// automation's), a string is taken as written
inline QString exprParam(const QJsonObject& p, const QString& key, double scale = 1.0) {
    const QJsonValue v = p.value(key);
    if (v.isUndefined() || v.isNull()) return {};
    if (v.isDouble()) return QString::number(v.toDouble() * scale, 'g', 12);
    if (v.isBool()) return v.toBool() ? "1" : "0";
    if (v.isString()) return v.toString().trimmed();
    fail("bad_request", QString("\"%1\" must be a number or an expression").arg(key));
}

inline void checkSymbol(const SceneGraph& g, const QString& name, int exceptId = -1) {
    if (!expr::isValidName(name))
        fail("bad_request", QString("\"%1\" can't be used in expressions: use letters, digits and _, starting with a letter").arg(name));
    if (g.isSymbolNameTaken(name, exceptId))
        fail("bad_request", QString("the name \"%1\" is taken (signals, actuators, sequences, sources and sinks share names)").arg(name));
}

inline QString lowerFirst(QString s) { if (!s.isEmpty()) s[0] = s[0].toLower(); return s; }

inline SensorType sensorFromName(const QString& name) {
    const QString n = name.toLower();
    if (n == "beam")     return SensorType::Beam;
    if (n == "zone")     return SensorType::Zone;
    if (n == "distance") return SensorType::Distance;
    if (n == "position") return SensorType::Position;
    fail("bad_request", QString("there is no sensor type \"%1\"; types: beam, zone, distance, position").arg(name));
}

} // namespace apicommon
