#pragma once
#include <QHostAddress>
#include <QTcpServer>

// Clients connect to "localhost", which Windows resolves to ::1 first; a
// refused connect there is retried for about 2 s before IPv4 is tried. So a
// server bound to 127.0.0.1 also listens on ::1, on the same port. Machines
// without IPv6 just don't get the second listener.
namespace locallisten {

// For QHostAddress::LocalHost: a server listening on ::1:port (port = the
// IPv4 server's actual port), or nullptr. Never fails the caller's start.
inline QTcpServer* ipv6Twin(QObject* parent, const QHostAddress& address, quint16 port) {
    if (address != QHostAddress(QHostAddress::LocalHost)) return nullptr;
    auto* s = new QTcpServer(parent);
    if (!s->listen(QHostAddress::LocalHostIPv6, port)) {
        delete s;
        return nullptr;
    }
    return s;
}

} // namespace locallisten
