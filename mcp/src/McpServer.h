#pragma once
#include "Tools.h"
#include <QJsonObject>
#include <QJsonValue>
#include <QObject>
#include <QPointer>
#include <QSet>
#include <QStringList>
#include <functional>
#include <map>
#include <memory>
#include <vector>

namespace mcp {

class Backend;
class McpServer;

// One tools/call in progress. A tool's `run` (or the server, for API tools)
// answers it exactly once with finish, finishContent or fail.
class ToolCall : public std::enable_shared_from_this<ToolCall> {
public:
    QJsonObject args;
    const Tool* tool = nullptr;
    QJsonValue  requestId;
    QJsonValue  progressToken;   // null: the client wants no progress
    QPointer<McpServer> server;

    Backend* backend() const;
    // A robot API request; `done` gets {"result"} or {"error"}. Not called
    // once this call has been answered or cancelled.
    void api(const QString& method, const QJsonObject& params, std::function<void(const QJsonObject&)> done);
    void progress(double progress, double total = -1, const QString& message = {});
    void finish(const QJsonValue& result);                       // JSON shown as text + structuredContent
    void finishContent(const QJsonArray& content, const QJsonObject& structured = {});
    void fail(const QString& message);                           // a tool error the agent sees
    void failApi(const QJsonObject& error);                      // {code, message}: with a hint
    bool answered() const { return m_answered; }
    bool cancelled() const { return m_cancelled; }
    // Called when the client cancels (notifications/cancelled)
    std::function<void()> onCancel;

private:
    friend class McpServer;
    void answer(const QJsonObject& result);
    bool m_answered = false, m_cancelled = false;
};

// A resource the server lists (resources/list) and reads (resources/read)
struct Resource {
    QString uri, name, title, description, mimeType = "application/json";
    // Reads it: done(text) or fail(message)
    std::function<void(McpServer*, std::function<void(const QString&)> done,
                       std::function<void(const QString&)> fail)> read;
};

// A resource template (resources/templates/list): motionstudio://object/{id}
struct ResourceTemplate {
    QString uriTemplate, name, title, description, mimeType = "application/json";
    QString prefix;   // the URI up to the variable: matched by resources/read
    std::function<void(McpServer*, const QString& rest, std::function<void(const QString&)> done,
                       std::function<void(const QString&)> fail)> read;
};

// A prompt (prompts/list, prompts/get)
struct Prompt {
    QString name, title, description;
    struct Arg { QString name, description; bool required = false; };
    std::vector<Arg> args;
    std::function<QString(const QJsonObject& args)> text;
};

// The Model Context Protocol (JSON-RPC 2.0) for MotionStudio, independent of
// the transport: stdio (motionstudio-mcp) or HTTP (the app). Messages come in
// through handle(); everything going out goes to the sink set with setOut().
class McpServer : public QObject {
    Q_OBJECT
public:
    // `related`: the request a message belongs to (progress, its answer), or
    // null for one that belongs to no request (list_changed)
    using Out = std::function<void(const QJsonObject& message, const QJsonValue& related)>;

    explicit McpServer(Backend* backend, QObject* parent = nullptr);
    ~McpServer() override;

    void     setOut(Out out) { m_out = std::move(out); }
    void     setBackend(Backend* backend);
    Backend* backend() const { return m_backend; }

    // The catalog; tools are offered when their toolset is on (all by default)
    void addTools(std::vector<Tool> tools);
    void addResource(Resource r) { m_resources.push_back(std::move(r)); }
    void addResourceTemplate(ResourceTemplate r) { m_templates.push_back(std::move(r)); }
    void addPrompt(Prompt p) { m_prompts.push_back(std::move(p)); }
    void setToolsets(const QStringList& enabled);   // empty: all
    void setExcludedTools(const QStringList& names);
    void setReadOnly(bool readOnly);
    QStringList toolsets() const { return m_toolsets; }
    const std::vector<Tool>& allTools() const { return m_tools; }
    std::vector<const Tool*> visibleTools() const;
    const Tool* findTool(const QString& name) const;

    // Longest a moving tool waits before answering "still running" (real seconds)
    void setMaxWait(int seconds) { m_maxWait = seconds; }
    int  maxWait() const { return m_maxWait; }
    void setDefaultTimeout(int seconds) { m_timeout = seconds; }

    void handle(const QJsonObject& message);
    // A JSON text: one message or (2025-03-26) a batch array
    void handleText(const QByteArray& text);

    QString clientName() const { return m_clientName; }
    QString protocolVersion() const { return m_version; }
    bool    initialized() const { return m_initialized; }
    void    notify(const QString& method, const QJsonObject& params, const QJsonValue& related = {});
    // A resource changed (the scene, after an edit): tells subscribers
    void    resourceChanged(const QString& uri);

    static const QStringList& supportedVersions();
    static QString instructions();
    static QString hintFor(const QString& code);

signals:
    void initializedChanged(const QString& clientName);
    // A tool finished: its name and "ok" or the error
    void toolCalled(const QString& tool, const QString& outcome);

private:
    friend class ToolCall;
    void reply(const QJsonValue& id, const QJsonValue& result);
    void replyError(const QJsonValue& id, int code, const QString& message);
    void send(const QJsonObject& msg, const QJsonValue& related);
    void onInitialize(const QJsonValue& id, const QJsonObject& params);
    void onToolsList(const QJsonValue& id, const QJsonObject& params);
    void onToolsCall(const QJsonValue& id, const QJsonObject& params);
    void onResourcesList(const QJsonValue& id);
    void onResourcesRead(const QJsonValue& id, const QJsonObject& params);
    void onPromptsList(const QJsonValue& id);
    void onPromptsGet(const QJsonValue& id, const QJsonObject& params);
    void runApiTool(std::shared_ptr<ToolCall> call);
    void waitForMotion(std::shared_ptr<ToolCall> call, int motion, qint64 startedMs);
    void finished(ToolCall* call, const QJsonObject& result);
    void toolsChanged();

    Backend*  m_backend = nullptr;
    Out       m_out;
    std::vector<Tool> m_tools;
    std::vector<Resource> m_resources;
    std::vector<ResourceTemplate> m_templates;
    std::vector<Prompt> m_prompts;
    QStringList m_toolsets, m_excluded;
    bool      m_readOnly = false;
    int       m_maxWait = 30;
    int       m_timeout = 120;
    QString   m_clientName, m_version;
    bool      m_initialized = false;
    QSet<QString> m_subscribed;
    std::map<QString, std::shared_ptr<ToolCall>> m_calls;   // in flight, by request id (as text): owns them
};

} // namespace mcp
