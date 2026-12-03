// motionstudio-mcp: MotionStudio for AI agents. A Model Context Protocol
// server on stdio that drives the MotionStudio app (or a headless
// motionstudio-server it starts) through the robot API.
//
//   claude mcp add motionstudio -- /path/to/motionstudio-mcp
//   agy mcp add motionstudio /path/to/motionstudio-mcp
#include "src/McpServer.h"
#include "src/Resources.h"
#include "src/Session.h"
#include "src/StdioTransport.h"
#include "src/TcpBackend.h"
#include <QCommandLineParser>
#include <QCoreApplication>
#include <QTextStream>
#include <cstdio>

using namespace mcp;

namespace {

void err(const QString& s) {
    std::fputs((s + '\n').toUtf8().constData(), stderr);
    std::fflush(stderr);
}

// The catalog as Markdown (README, checks)
QString catalogMarkdown(const McpServer& server) {
    QString out;
    QTextStream t(&out);
    for (const auto& [set, about] : toolsets()) {
        t << "\n### " << set << "\n\n" << about << ".\n\n| Tool | What it does |\n|---|---|\n";
        for (const Tool& tool : server.allTools()) {
            if (tool.toolset != set) continue;
            QString d = tool.description.section(". ", 0, 0);
            if (!d.endsWith('.')) d += '.';
            t << "| `" << tool.name << "` | " << d.replace('|', "\\|") << " |\n";
        }
    }
    return out;
}

} // namespace

int main(int argc, char** argv) {
    QCoreApplication app(argc, argv);
    app.setApplicationName("motionstudio-mcp");
    app.setApplicationVersion(MS_VERSION);

    QCommandLineParser cli;
    cli.setApplicationDescription(
        "MotionStudio for AI agents: a Model Context Protocol server on stdio. It drives the MotionStudio app "
        "through its robot API (Tools > Robot API, port 5800), or a headless motionstudio-server it starts.");
    cli.addHelpOption();
    cli.addVersionOption();
    QCommandLineOption hostOpt("host", "Where MotionStudio's robot API is (default 127.0.0.1).", "host", "127.0.0.1");
    QCommandLineOption portOpt({"p", "port"}, "Its port (default 5800).", "port", "5800");
    QCommandLineOption toolsetsOpt("toolsets", "Only these toolsets, comma-separated (default: all). --list-toolsets shows them.", "names");
    QCommandLineOption excludeOpt("exclude", "Leave out these tools, comma-separated.", "names");
    QCommandLineOption readOnlyOpt("read-only", "Only tools that change nothing (look, but don't touch).");
    QCommandLineOption maxWaitOpt("max-wait", "Longest a move waits before answering with its motion id (seconds, default 30).", "s", "30");
    QCommandLineOption appOpt("app", "The MotionStudio program for studio_launch_app (default: found next to this one).", "path");
    QCommandLineOption serverOpt("server", "The motionstudio-server program for studio_start_headless (default: next to this one).", "path");
    QCommandLineOption listToolsOpt("list-tools", "Print the tools as Markdown and exit.");
    QCommandLineOption listToolsetsOpt("list-toolsets", "Print the toolsets and exit.");
    cli.addOptions({hostOpt, portOpt, toolsetsOpt, excludeOpt, readOnlyOpt, maxWaitOpt, appOpt, serverOpt,
                    listToolsOpt, listToolsetsOpt});
    cli.process(app);

    const quint16 port = quint16(cli.value(portOpt).toUInt());
    TcpBackend backend(cli.value(hostOpt), port);
    McpServer server(&backend);
    Session::Options so;
    so.host = cli.value(hostOpt);
    so.port = port;
    so.appPath = cli.value(appOpt);
    so.serverPath = cli.value(serverOpt);
    Session session(&server, &backend, so);

    server.addTools(session.tools());
    server.addTools(apiTools());
    addStandardResources(server);
    addStandardPrompts(server);
    server.setMaxWait(qMax(1, cli.value(maxWaitOpt).toInt()));
    if (cli.isSet(toolsetsOpt)) {
        QStringList sets = cli.value(toolsetsOpt).split(',', Qt::SkipEmptyParts);
        for (QString& s : sets) s = s.trimmed();
        for (const QString& s : sets) {
            bool known = false;
            for (const auto& [name, about] : toolsets()) known |= name == s;
            if (!known) { err("Unknown toolset \"" + s + "\" (see --list-toolsets)"); return 2; }
        }
        server.setToolsets(sets);
    }
    if (cli.isSet(excludeOpt)) {
        QStringList ex = cli.value(excludeOpt).split(',', Qt::SkipEmptyParts);
        for (QString& s : ex) s = s.trimmed();
        server.setExcludedTools(ex);
    }
    server.setReadOnly(cli.isSet(readOnlyOpt));

    if (cli.isSet(listToolsetsOpt)) {
        for (const auto& [name, about] : toolsets()) std::printf("%-12s %s\n", qPrintable(name), about.toUtf8().constData());
        return 0;
    }
    if (cli.isSet(listToolsOpt)) {
        std::fputs(catalogMarkdown(server).toUtf8().constData(), stdout);
        return 0;
    }

    StdioTransport stdio(&server);
    QObject::connect(&stdio, &StdioTransport::closed, &app, &QCoreApplication::quit);
    stdio.start();
    err(QString("motionstudio-mcp %1: %2 tools, MotionStudio expected on %3")
            .arg(MS_VERSION).arg(server.visibleTools().size()).arg(backend.describe()));
    return app.exec();
}
