#include "McpPanel.h"
#include "HelpDialog.h"
#include "Theme.h"
#include "io/ApiServer.h"
#include "src/AppHost.h"
#include "src/Tools.h"
#include <QApplication>
#include <QCheckBox>
#include <QClipboard>
#include <QComboBox>
#include <QCoreApplication>
#include <QDir>
#include <QFileInfo>
#include <QHBoxLayout>
#include <QHeaderView>
#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonObject>
#include <QLabel>
#include <QLineEdit>
#include <QListWidget>
#include <QPlainTextEdit>
#include <QPushButton>
#include <QRandomGenerator>
#include <QSettings>
#include <QSpinBox>
#include <QSplitter>
#include <QTime>
#include <QTreeWidget>
#include <QVBoxLayout>
#include <cmath>

namespace {
QSettings settings() { return QSettings("MotionStudio", "MotionStudio"); }

QLabel* heading(const QString& text) {
    auto* l = new QLabel(text);
    l->setObjectName("subheading");
    return l;
}
QLabel* hint(const QString& text) {
    auto* l = new QLabel(text);
    l->setObjectName("hint");
    l->setWordWrap(true);
    return l;
}

QString quoted(const QString& s) { return s.contains(' ') ? '"' + s + '"' : s; }
QString json(const QJsonObject& o) { return QString::fromUtf8(QJsonDocument(o).toJson(QJsonDocument::Indented)).trimmed(); }

enum Client { ClaudeCode, ClaudeDesktop, Cursor, VsCode, Codex, Antigravity, Other };
const char* kClients[] = {"Claude Code", "Claude Desktop", "Cursor", "VS Code (Copilot)", "Codex", "Antigravity (agy)", "Other"};
} // namespace

QString McpPanel::bridgeProgram() {
#ifdef Q_OS_WIN
    const QString exe = "motionstudio-mcp.exe";
#else
    const QString exe = "motionstudio-mcp";
#endif
    const QString here = QDir(QCoreApplication::applicationDirPath()).filePath(exe);
    return QFileInfo::exists(here) ? QDir::toNativeSeparators(here) : exe;
}

void McpPanel::restore(mcp::AppHost* host) {
    QSettings s = settings();
    QStringList sets = s.value("mcp/toolsets").toStringList();
    host->setToolsets(sets);
    host->setReadOnly(s.value("mcp/readOnly", false).toBool());
    if (s.value("mcp/run", false).toBool())
        host->start(quint16(s.value("mcp/port", mcp::AppHost::kDefaultPort).toInt()),
                    s.value("mcp/any", false).toBool() ? QHostAddress::Any : QHostAddress::LocalHost,
                    s.value("mcp/token").toString());
}

McpPanel::McpPanel(mcp::AppHost* host, ApiServer* api, QWidget* parent) : QWidget(parent), m_host(host), m_api(api) {
    QSettings s = settings();
    auto* vb = new QVBoxLayout(this);
    vb->setContentsMargins(10, 4, 10, 6);
    vb->setSpacing(6);

    vb->addWidget(hint("AI agents can build, run and inspect your models here: they call MotionStudio's tools through "
                       "MCP (Model Context Protocol). Set an agent up once below, then ask it in plain words."));

    // ── Connect an agent ──
    vb->addWidget(heading("CONNECT AN AGENT"));
    auto* pick = new QHBoxLayout;
    m_client = new QComboBox;
    for (const char* c : kClients) m_client->addItem(c);
    m_client->setCurrentIndex(std::clamp(s.value("mcp/client", 0).toInt(), 0, int(std::size(kClients)) - 1));
    m_client->setAccessibleName("Agent");
    m_via = new QComboBox;
    m_via->addItem(Theme::icon("square-terminal"), "Local program (recommended)", "stdio");
    m_via->addItem(Theme::icon("link"), "This app's URL (HTTP)", "http");
    m_via->setCurrentIndex(s.value("mcp/via", "stdio").toString() == "http" ? 1 : 0);
    m_via->setToolTip("Local program: the agent starts motionstudio-mcp, which drives this app through the robot API "
                      "(Tools › Robot API) and can open the app or a headless engine itself.\n"
                      "URL: the agent connects to the MCP server inside this app (turn it on below).");
    m_via->setAccessibleName("Connection");
    pick->addWidget(m_client, 1);
    pick->addWidget(m_via, 1);
    vb->addLayout(pick);
    m_where = hint({});
    vb->addWidget(m_where);
    m_snippet = new QPlainTextEdit;
    m_snippet->setObjectName("code");
    m_snippet->setReadOnly(true);
    m_snippet->setLineWrapMode(QPlainTextEdit::WidgetWidth);
    m_snippet->setVerticalScrollBarPolicy(Qt::ScrollBarAsNeeded);
    m_snippet->setAccessibleName("Setup");
    vb->addWidget(m_snippet);
    auto* copyRow = new QHBoxLayout;
    auto* copy = new QPushButton(Theme::icon("copy"), "Copy");
    copy->setToolTip("Copy the setup to the clipboard");
    auto* guide = new QPushButton(Theme::icon("book-open"), "Guide");
    guide->setToolTip("How agents work with MotionStudio (Help › AI Agents)");
    copyRow->addWidget(copy);
    copyRow->addWidget(guide);
    copyRow->addStretch();
    vb->addLayout(copyRow);
    connect(copy, &QPushButton::clicked, this, [this] { QApplication::clipboard()->setText(m_snippet->toPlainText()); });
    connect(guide, &QPushButton::clicked, this, [this] { HelpDialog::showTopic("agents", this); });

    // ── The HTTP endpoint ──
    vb->addWidget(heading("MCP SERVER IN THE APP"));
    auto* runRow = new QHBoxLayout;
    m_run = new QCheckBox("Serve on port");
    m_run->setToolTip("Agents that connect by URL use http://127.0.0.1:<port>/mcp");
    m_port = new QSpinBox;
    m_port->setRange(1, 65535);
    m_port->setValue(m_host->isListening() ? m_host->port() : s.value("mcp/port", mcp::AppHost::kDefaultPort).toInt());
    m_port->setAccessibleName("Port");
    m_any = new QCheckBox("Other computers");
    m_any->setToolTip("Listen on every network interface, so agents on other computers can connect.\n"
                      "Anyone on the network could then drive the model: set a token.");
    m_any->setChecked(s.value("mcp/any", false).toBool());
    m_run->setChecked(m_host->isListening());
    runRow->addWidget(m_run);
    runRow->addWidget(m_port);
    runRow->addWidget(m_any);
    runRow->addStretch();
    vb->addLayout(runRow);
    auto* tokenRow = new QHBoxLayout;
    m_token = new QLineEdit(s.value("mcp/token").toString());
    m_token->setPlaceholderText("Token (optional)");
    m_token->setToolTip("When set, agents must send it as \"Authorization: Bearer <token>\"");
    m_token->setAccessibleName("Token");
    auto* gen = new QPushButton(Theme::icon("refresh-cw"), "New");
    gen->setToolTip("Make a random token");
    tokenRow->addWidget(m_token, 1);
    tokenRow->addWidget(gen);
    vb->addLayout(tokenRow);
    m_status = new QLabel;
    m_status->setWordWrap(true);
    vb->addWidget(m_status);
    connect(gen, &QPushButton::clicked, this, [this] {
        QString t;
        for (int i = 0; i < 4; ++i) t += QString::number(QRandomGenerator::system()->generate(), 36);
        m_token->setText(t.left(24));
        applyServer();
    });
    connect(m_run, &QCheckBox::toggled, this, &McpPanel::applyServer);
    connect(m_any, &QCheckBox::toggled, this, &McpPanel::applyServer);
    connect(m_port, &QSpinBox::editingFinished, this, [this] { if (m_run->isChecked()) applyServer(); else updateSnippet(); });
    connect(m_token, &QLineEdit::editingFinished, this, &McpPanel::applyServer);

    // ── Toolsets ──
    auto* split = new QSplitter(Qt::Vertical);
    split->setChildrenCollapsible(false);
    auto* setsBox = new QWidget;
    auto* sl = new QVBoxLayout(setsBox);
    sl->setContentsMargins(0, 0, 0, 0);
    sl->setSpacing(4);
    sl->addWidget(heading("TOOLS AGENTS GET"));
    m_toolsets = new QListWidget;
    m_toolsets->setAccessibleName("Toolsets");
    m_toolsets->setWordWrap(true);
    m_toolsets->setHorizontalScrollBarPolicy(Qt::ScrollBarAlwaysOff);
    const QStringList saved = s.value("mcp/toolsets").toStringList();
    for (const auto& [name, about] : mcp::toolsets()) {
        auto* it = new QListWidgetItem(QString("%1 — %2").arg(name, about));
        it->setToolTip(about);
        it->setData(Qt::UserRole, name);
        it->setFlags(it->flags() | Qt::ItemIsUserCheckable);
        const bool on = name == "session" || saved.isEmpty() || saved.contains(name);
        it->setCheckState(on ? Qt::Checked : Qt::Unchecked);
        if (name == "session") it->setFlags(it->flags() & ~Qt::ItemIsEnabled);   // always there
        m_toolsets->addItem(it);
    }
    sl->addWidget(m_toolsets, 1);
    m_readOnly = new QCheckBox("Read only: agents can look, not change anything");
    m_readOnly->setChecked(s.value("mcp/readOnly", false).toBool());
    sl->addWidget(m_readOnly);
    split->addWidget(setsBox);
    connect(m_toolsets, &QListWidget::itemChanged, this, &McpPanel::saveToolsets);
    connect(m_readOnly, &QCheckBox::toggled, this, &McpPanel::saveToolsets);

    // ── Activity ──
    auto* logBox = new QWidget;
    auto* ll = new QVBoxLayout(logBox);
    ll->setContentsMargins(0, 0, 0, 0);
    ll->setSpacing(4);
    auto* logHead = new QHBoxLayout;
    logHead->addWidget(heading("ACTIVITY (AGENTS AND PROGRAMS)"));
    logHead->addStretch();
    m_pause = new QPushButton(Theme::icon("pause"), {});
    m_pause->setObjectName("iconButton");
    m_pause->setCheckable(true);
    m_pause->setToolTip("Pause the log");
    m_pause->setAccessibleName("Pause the log");
    auto* clear = new QPushButton(Theme::icon("eraser"), {});
    clear->setObjectName("iconButton");
    clear->setToolTip("Clear the log");
    clear->setAccessibleName("Clear the log");
    logHead->addWidget(m_pause);
    logHead->addWidget(clear);
    ll->addLayout(logHead);
    m_log = new QTreeWidget;
    m_log->setHeaderLabels({"Time", "Who", "Request", "Result"});
    m_log->setRootIsDecorated(false);
    m_log->setUniformRowHeights(true);
    m_log->header()->setSectionResizeMode(QHeaderView::ResizeToContents);
    m_log->header()->setStretchLastSection(true);
    m_log->setAccessibleName("Activity");
    ll->addWidget(m_log, 1);
    split->addWidget(logBox);
    split->setSizes({260, 160});
    vb->addWidget(split, 1);
    connect(clear, &QPushButton::clicked, m_log, &QTreeWidget::clear);
    connect(m_api, &ApiServer::requestHandled, this, &McpPanel::logRequest);

    connect(m_client, &QComboBox::currentIndexChanged, this, [this](int i) { settings().setValue("mcp/client", i); updateSnippet(); });
    connect(m_via, &QComboBox::currentIndexChanged, this, [this] { settings().setValue("mcp/via", m_via->currentData()); updateSnippet(); });
    connect(m_host, &mcp::AppHost::sessionsChanged, this, &McpPanel::updateStatus);
    connect(Theme::notifier(), &Theme::Notifier::changed, this, &McpPanel::updateStatus);
    updateStatus();
    updateSnippet();
}

QStringList McpPanel::chosenToolsets() const {
    QStringList on;
    bool all = true;
    for (int i = 0; i < m_toolsets->count(); ++i) {
        const QListWidgetItem* it = m_toolsets->item(i);
        if (it->checkState() == Qt::Checked) on << it->data(Qt::UserRole).toString();
        else all = false;
    }
    return all ? QStringList() : on;
}

void McpPanel::saveToolsets() {
    const QStringList sets = chosenToolsets();
    QSettings s = settings();
    s.setValue("mcp/toolsets", sets);
    s.setValue("mcp/readOnly", m_readOnly->isChecked());
    m_host->setToolsets(sets);
    m_host->setReadOnly(m_readOnly->isChecked());
    updateSnippet();
}

void McpPanel::applyServer() {
    QSettings s = settings();
    s.setValue("mcp/run", m_run->isChecked());
    s.setValue("mcp/port", m_port->value());
    s.setValue("mcp/any", m_any->isChecked());
    s.setValue("mcp/token", m_token->text().trimmed());
    m_host->stop();
    if (m_run->isChecked() && !m_host->start(quint16(m_port->value()), m_any->isChecked() ? QHostAddress::Any : QHostAddress::LocalHost,
                                              m_token->text().trimmed())) {
        // stays ticked, so the user sees which setting failed
    }
    updateStatus();
    updateSnippet();
    emit statusChanged();
}

void McpPanel::updateStatus() {
    QString text, tone;
    if (m_host->isListening()) {
        const int n = m_host->sessionCount();
        text = QString("● Serving %1 — %2 agent session%3").arg(m_host->url()).arg(n).arg(n == 1 ? "" : "s");
        if (m_any->isChecked()) text += m_token->text().trimmed().isEmpty() ? " · other computers, no token!" : " · other computers, token";
        tone = "ok";
    } else if (m_run->isChecked()) {
        text = "Can't serve on this port: " + m_host->lastError();
        tone = "error";
    } else {
        text = "Off. Agents set up as a local program don't need it.";
    }
    m_status->setText(text);
    m_status->setProperty("tone", tone);
    Theme::repolish(m_status);
}

void McpPanel::updateSnippet() {
    const Client client = Client(m_client->currentIndex());
    const bool http = m_via->currentData().toString() == "http";
    const QString program = bridgeProgram();
    QStringList args;
    const QStringList sets = chosenToolsets();
    if (!sets.isEmpty()) args << "--toolsets" << sets.join(',');
    if (m_readOnly->isChecked()) args << "--read-only";
    const QString url = QString("http://127.0.0.1:%1/mcp").arg(m_port->value());
    const QString token = m_token->text().trimmed();
    const QString bearer = "Authorization: Bearer " + token;
    QJsonArray argsJson;
    for (const QString& a : args) argsJson.append(a);
    QString code, where;

    if (http && client == ClaudeDesktop) {
        where = "Claude Desktop starts local programs: use \"Local program\" for it.";
        code = {};
    } else if (http) {
        switch (client) {
        case ClaudeCode:
            where = "Run in a terminal (in your project folder):";
            code = "claude mcp add --transport http motionstudio " + url + (token.isEmpty() ? "" : " --header \"" + bearer + "\"");
            break;
        case Cursor:
            where = "Put in ~/.cursor/mcp.json (or .cursor/mcp.json in a project):";
            code = json(QJsonObject{{"mcpServers", QJsonObject{{"motionstudio", token.isEmpty()
                ? QJsonObject{{"url", url}} : QJsonObject{{"url", url}, {"headers", QJsonObject{{"Authorization", "Bearer " + token}}}}}}}});
            break;
        case VsCode:
            where = "Put in .vscode/mcp.json in your workspace:";
            code = json(QJsonObject{{"servers", QJsonObject{{"motionstudio", token.isEmpty()
                ? QJsonObject{{"type", "http"}, {"url", url}}
                : QJsonObject{{"type", "http"}, {"url", url}, {"headers", QJsonObject{{"Authorization", "Bearer " + token}}}}}}}});
            break;
        case Codex:
            where = token.isEmpty() ? "Run in a terminal:" : "Run in a terminal (the token goes in MOTIONSTUDIO_TOKEN):";
            code = "codex mcp add motionstudio --url " + url + (token.isEmpty() ? "" : " --bearer-token-env-var MOTIONSTUDIO_TOKEN");
            break;
        case Antigravity:
            where = "Run in a terminal:";
            code = "agy mcp add " + (token.isEmpty() ? QString() : "--header \"" + bearer + "\" ") + "motionstudio " + url;
            break;
        default:
            where = "Any MCP client that speaks Streamable HTTP:";
            code = url + (token.isEmpty() ? "" : "\n" + bearer);
            break;
        }
        if (!m_host->isListening()) where = "Turn on the MCP server below first. " + where;
    } else {
        const QString line = quoted(program) + (args.isEmpty() ? "" : " " + args.join(' '));
        switch (client) {
        case ClaudeCode:
            where = "Run in a terminal (in your project folder):";
            code = "claude mcp add motionstudio -- " + line;
            break;
        case ClaudeDesktop:
            where = "Put in claude_desktop_config.json (Settings › Developer › Edit Config), then restart Claude Desktop:";
            code = json(QJsonObject{{"mcpServers", QJsonObject{{"motionstudio", QJsonObject{{"command", program}, {"args", argsJson}}}}}});
            break;
        case Cursor:
            where = "Put in ~/.cursor/mcp.json (or .cursor/mcp.json in a project):";
            code = json(QJsonObject{{"mcpServers", QJsonObject{{"motionstudio", QJsonObject{{"command", program}, {"args", argsJson}}}}}});
            break;
        case VsCode:
            where = "Put in .vscode/mcp.json in your workspace:";
            code = json(QJsonObject{{"servers", QJsonObject{{"motionstudio", QJsonObject{{"type", "stdio"}, {"command", program}, {"args", argsJson}}}}}});
            break;
        case Codex:
            where = "Run in a terminal:";
            code = "codex mcp add motionstudio -- " + line;
            break;
        case Antigravity:
            where = "Run in a terminal:";
            code = "agy mcp add motionstudio " + (args.isEmpty() ? quoted(program) : "-- " + line);
            break;
        default:
            where = "Any MCP client: start this program; it speaks MCP on stdin/stdout:";
            code = line;
            break;
        }
        if (!m_api->isListening()) where = "Turn on the robot API (Tools › Robot API) for it. " + where;
    }
    m_where->setText(where);
    m_snippet->setPlainText(code);
    m_snippet->setVisible(!code.isEmpty());
    // As tall as the setup (a command is a line or two, a settings file more), at most 12 lines
    const QFontMetrics fm(m_snippet->font());
    const int width = std::max(80, m_snippet->viewport()->width() - 8);
    int lines = 0;
    for (const QString& l : code.split('\n')) lines += std::max(1, int(std::ceil(double(fm.horizontalAdvance(l)) / width)));
    m_snippet->setFixedHeight(fm.lineSpacing() * std::clamp(lines + 1, 2, 12) + 12);
}

void McpPanel::logRequest(const QString& client, const QString& method, const QString& outcome) {
    if (m_pause->isChecked()) return;
    auto* it = new QTreeWidgetItem({QTime::currentTime().toString("HH:mm:ss"), client.isEmpty() ? QString("program") : client,
                                    method, outcome});
    it->setToolTip(3, outcome);
    m_log->addTopLevelItem(it);
    while (m_log->topLevelItemCount() > 500) delete m_log->takeTopLevelItem(0);
    m_log->scrollToBottom();
}

void McpPanel::resizeEvent(QResizeEvent* e) {
    QWidget::resizeEvent(e);
    updateSnippet();   // the setup box's height follows the wrapping
}
