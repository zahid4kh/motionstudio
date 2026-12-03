#pragma once
#include <QHostAddress>
#include <QString>

class QObject;
class QTcpServer;

// Listening sockets for the app's servers (Robot API, Modbus, the OPC UA port probe).
namespace tcplisten {

// QTcpServer::listen, except that on Windows the port is bound exclusively
// (SO_EXCLUSIVEADDRUSE). Without it Windows lets one program listen on
// 127.0.0.1:port and another on every interface at the same port, and the
// second one starts "successfully". On failure *error says why.
bool listen(QTcpServer* server, const QHostAddress& address, quint16 port, QString* error = nullptr);

// Clients connect to "localhost", which Windows resolves to ::1 first; a
// refused connect there is retried for about 2 s before IPv4 is tried. So a
// server on QHostAddress::LocalHost also listens on ::1, on the same port:
// this returns that second server, or nullptr (other addresses, or no IPv6).
// It never fails the caller's start.
QTcpServer* ipv6Twin(QObject* parent, const QHostAddress& address, quint16 port);

// Windows: whether any program listens on this TCP port, on any address
// (IPv4 or IPv6). For servers whose sockets we don't make ourselves
// (open62541 binds with SO_REUSEADDR, which Windows lets share a port).
// Elsewhere false: the bind itself fails there.
bool portHasListener(quint16 port);

} // namespace tcplisten
