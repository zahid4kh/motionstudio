#pragma once
#include <QWidget>

class ApiServer;
class QCheckBox;
class QComboBox;
class QLabel;
class QLineEdit;
class QListWidget;
class QPlainTextEdit;
class QPushButton;
class QSpinBox;
class QTreeWidget;
namespace mcp { class AppHost; }

// Tools › AI Agents: lets AI agents (Claude Code, Claude Desktop, Cursor,
// VS Code, Codex, Antigravity …) work in MotionStudio through MCP. It runs
// the in-app HTTP endpoint, writes the setup for each agent (the local
// motionstudio-mcp program, or this app's URL), picks the toolsets agents
// get, and logs what programs and agents ask the robot API.
class McpPanel : public QWidget {
    Q_OBJECT
public:
    McpPanel(mcp::AppHost* host, ApiServer* api, QWidget* parent = nullptr);

    // Starts the HTTP endpoint if it was on last time (QSettings mcp/…)
    static void restore(mcp::AppHost* host);
    // The motionstudio-mcp program next to this app, else its bare name
    static QString bridgeProgram();

signals:
    void statusChanged();

protected:
    void resizeEvent(QResizeEvent* e) override;

private:
    void applyServer();
    void updateStatus();
    void updateSnippet();
    void saveToolsets();
    QStringList chosenToolsets() const;   // empty: all
    void logRequest(const QString& client, const QString& method, const QString& outcome);

    mcp::AppHost*   m_host;
    ApiServer*      m_api;
    QCheckBox*      m_run = nullptr;
    QSpinBox*       m_port = nullptr;
    QCheckBox*      m_any = nullptr;
    QLineEdit*      m_token = nullptr;
    QLabel*         m_status = nullptr;
    QComboBox*      m_client = nullptr;
    QComboBox*      m_via = nullptr;
    QPlainTextEdit* m_snippet = nullptr;
    QLabel*         m_where = nullptr;
    QListWidget*    m_toolsets = nullptr;
    QCheckBox*      m_readOnly = nullptr;
    QTreeWidget*    m_log = nullptr;
    QPushButton*    m_pause = nullptr;
};
