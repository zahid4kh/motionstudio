#pragma once
#include <QJsonArray>
#include <QJsonObject>
#include <QString>
#include <QStringList>
#include <functional>
#include <memory>
#include <vector>

namespace mcp {

class Backend;
class ToolCall;

// One MCP tool. Most map straight onto a robot API method (`method`): the
// tool's arguments are the method's params. Others run C++ (`run`).
struct Tool {
    QString     name;          // snake_case, unique (scene_open)
    QString     title;         // for people ("Open a project")
    QString     description;   // for the agent: what, units, frames, when
    QString     toolset;       // project, objects, mechanics, automation, simulation, robots …
    QString     method;        // the API method, or empty when `run` is set
    QJsonObject schema;        // inputSchema (a JSON Schema object)
    bool readOnly = false, destructive = false, idempotent = false, openWorld = false;
    // The method makes a motion and takes `wait`: the server waits for it
    // itself (capped, with progress and cancel)
    bool motion = false;
    // Longest an answer may take (real seconds); 0 = the server's default
    int  timeout = 0;
    std::function<void(std::shared_ptr<ToolCall>)> run;
    // Adjusts the arguments before they are sent as params
    std::function<QJsonObject(const QJsonObject&)> mapArgs;

    QJsonObject toJson() const;   // the tools/list entry
};

// ── JSON Schema helpers ──────────────────────────────────────────────────────
namespace schema {
QJsonObject str(const QString& desc, const QStringList& oneOf = {});
QJsonObject num(const QString& desc);
QJsonObject integer(const QString& desc);
QJsonObject boolean(const QString& desc);
QJsonObject numOrExpr(const QString& desc);           // a number, or an expression string
QJsonObject vec3(const QString& desc);                // {x, y, z}
QJsonObject pose(const QString& desc);                // {x, y, z, rx, ry, rz}, all optional
QJsonObject object(const QString& desc, const QJsonObject& props = {}, const QStringList& required = {},
                   bool additional = true);
QJsonObject array(const QString& desc, const QJsonObject& items);
QJsonObject map(const QString& desc, const QJsonObject& values);   // {name: value}
QJsonObject any(const QString& desc);
} // namespace schema

// Builds a Tool fluently: T("scene_open", "scene.open").title(…).desc(…).arg(…)
class T {
public:
    T(const QString& name, const QString& method = {});
    T& title(const QString& t) { m_t.title = t; return *this; }
    T& desc(const QString& d) { m_t.description = d; return *this; }
    T& set(const QString& s) { m_t.toolset = s; return *this; }
    T& arg(const QString& name, const QJsonObject& s, bool required = false);
    T& readOnly() { m_t.readOnly = true; m_t.idempotent = true; return *this; }
    T& destructive() { m_t.destructive = true; return *this; }
    T& idempotent() { m_t.idempotent = true; return *this; }
    T& openWorld() { m_t.openWorld = true; return *this; }
    T& motion() { m_t.motion = true; return *this; }
    T& timeout(int s) { m_t.timeout = s; return *this; }
    T& run(std::function<void(std::shared_ptr<ToolCall>)> f) { m_t.run = std::move(f); return *this; }
    T& mapArgs(std::function<QJsonObject(const QJsonObject&)> f) { m_t.mapArgs = std::move(f); return *this; }
    operator Tool() const;
private:
    Tool m_t;
    QJsonObject m_props;
    QStringList m_required;
};

// The tools the API methods give, by toolset (ToolsApi.cpp)
std::vector<Tool> apiTools();
// Toolset names in display order, with a line about each
const std::vector<std::pair<QString, QString>>& toolsets();
// API methods with no tool on purpose (hello: the backend says it itself)
const QStringList& methodsWithoutTool();

} // namespace mcp
