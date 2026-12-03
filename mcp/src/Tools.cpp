#include "Tools.h"

namespace mcp {

QJsonObject Tool::toJson() const {
    QJsonObject annotations{{"title", title}, {"readOnlyHint", readOnly}, {"destructiveHint", destructive},
                            {"idempotentHint", idempotent}, {"openWorldHint", openWorld}};
    return QJsonObject{{"name", name}, {"title", title}, {"description", description},
                       {"inputSchema", schema}, {"annotations", annotations}};
}

namespace schema {

namespace {
QJsonObject withDesc(QJsonObject o, const QString& desc) {
    if (!desc.isEmpty()) o["description"] = desc;
    return o;
}
QJsonObject xyz(const QStringList& keys, const QString& unitNote) {
    QJsonObject props;
    for (const QString& k : keys) props[k] = QJsonObject{{"type", "number"}, {"description", unitNote}};
    return props;
}
} // namespace

QJsonObject str(const QString& desc, const QStringList& oneOf) {
    QJsonObject o{{"type", "string"}};
    if (!oneOf.isEmpty()) o["enum"] = QJsonArray::fromStringList(oneOf);
    return withDesc(o, desc);
}
QJsonObject num(const QString& desc) { return withDesc({{"type", "number"}}, desc); }
QJsonObject integer(const QString& desc) { return withDesc({{"type", "integer"}}, desc); }
QJsonObject boolean(const QString& desc) { return withDesc({{"type", "boolean"}}, desc); }
QJsonObject numOrExpr(const QString& desc) {
    return withDesc({{"type", QJsonArray{"number", "string"}}}, desc);
}
QJsonObject vec3(const QString& desc) {
    return withDesc({{"type", "object"}, {"properties", xyz({"x", "y", "z"}, "")}}, desc);
}
QJsonObject pose(const QString& desc) {
    QJsonObject props = xyz({"x", "y", "z"}, "mm");
    for (const QString& k : {"rx", "ry", "rz"}) props[k] = QJsonObject{{"type", "number"}, {"description", "degrees (Euler XYZ)"}};
    return withDesc({{"type", "object"}, {"properties", props}}, desc);
}
QJsonObject object(const QString& desc, const QJsonObject& props, const QStringList& required, bool additional) {
    QJsonObject o{{"type", "object"}};
    if (!props.isEmpty()) o["properties"] = props;
    if (!required.isEmpty()) o["required"] = QJsonArray::fromStringList(required);
    if (!additional) o["additionalProperties"] = false;
    return withDesc(o, desc);
}
QJsonObject array(const QString& desc, const QJsonObject& items) {
    return withDesc({{"type", "array"}, {"items", items}}, desc);
}
QJsonObject map(const QString& desc, const QJsonObject& values) {
    return withDesc({{"type", "object"}, {"additionalProperties", values}}, desc);
}
QJsonObject any(const QString& desc) { return withDesc({}, desc); }

} // namespace schema

T::T(const QString& name, const QString& method) {
    m_t.name = name;
    m_t.method = method;
}

T& T::arg(const QString& name, const QJsonObject& s, bool required) {
    m_props[name] = s;
    if (required) m_required << name;
    return *this;
}

T::operator Tool() const {
    Tool t = m_t;
    QJsonObject s{{"type", "object"}, {"properties", m_props}};
    if (!m_required.isEmpty()) s["required"] = QJsonArray::fromStringList(m_required);
    t.schema = s;
    return t;
}

} // namespace mcp
