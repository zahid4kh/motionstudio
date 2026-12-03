#pragma once
#include <QObject>
#include <QThread>

namespace mcp {

class McpServer;

// MCP over stdio: one JSON-RPC message per line on stdin and stdout; stdout
// carries nothing else (logs go to stderr). A thread reads stdin, because
// Qt can't watch a Windows pipe for reading. When stdin closes (the client
// went away), the application quits.
class StdioTransport : public QObject {
    Q_OBJECT
public:
    explicit StdioTransport(McpServer* server, QObject* parent = nullptr);
    ~StdioTransport() override;
    void start();

signals:
    void closed();

private:
    McpServer* m_server;
    QThread*   m_reader = nullptr;
};

} // namespace mcp
