#include "StdioTransport.h"
#include "McpServer.h"
#include <QJsonDocument>
#include <cstdio>
#include <iostream>
#include <string>
#ifdef Q_OS_WIN
#include <fcntl.h>
#include <io.h>
#endif

namespace mcp {

namespace {

// Reads lines from stdin until it closes
class Reader : public QThread {
    Q_OBJECT
public:
    using QThread::QThread;
signals:
    void line(const QByteArray& line);
    void eof();
protected:
    void run() override {
        // Line by line, as each message arrives (fread would wait for a full buffer)
        std::string l;
        while (std::getline(std::cin, l)) {
            QByteArray line = QByteArray::fromStdString(l).trimmed();
            if (!line.isEmpty()) emit this->line(line);
        }
        emit eof();
    }
};

} // namespace

StdioTransport::StdioTransport(McpServer* server, QObject* parent) : QObject(parent), m_server(server) {
#ifdef Q_OS_WIN
    _setmode(_fileno(stdin), _O_BINARY);    // no \r\n translation
    _setmode(_fileno(stdout), _O_BINARY);
#endif
    m_server->setOut([](const QJsonObject& msg, const QJsonValue&) {
        const QByteArray out = QJsonDocument(msg).toJson(QJsonDocument::Compact) + '\n';
        std::fwrite(out.constData(), 1, size_t(out.size()), stdout);
        std::fflush(stdout);
    });
}

StdioTransport::~StdioTransport() {
    // The reader blocks in fread: it ends with the process
    if (m_reader) m_reader->setParent(nullptr);
}

void StdioTransport::start() {
    auto* reader = new Reader(this);
    m_reader = reader;
    connect(reader, &Reader::line, this, [this](const QByteArray& l) { m_server->handleText(l); }, Qt::QueuedConnection);
    connect(reader, &Reader::eof, this, &StdioTransport::closed, Qt::QueuedConnection);
    reader->start();
}

} // namespace mcp

#include "StdioTransport.moc"
