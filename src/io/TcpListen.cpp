#include "TcpListen.h"
#include <QTcpServer>
#include <cstring>

#ifdef Q_OS_WIN
#include <winsock2.h>
#include <ws2tcpip.h>
#include <windows.h>
#include <iphlpapi.h>
#include <vector>
#endif

namespace tcplisten {

#ifdef Q_OS_WIN
namespace {

QString socketError(int code) {
    if (code == WSAEADDRINUSE) return QStringLiteral("The bound address is already in use");
    // What an exclusive bind gets when another program has the port on another address
    if (code == WSAEACCES) return QStringLiteral("The port is in use by another program, or reserved by Windows");
    wchar_t* text = nullptr;
    FormatMessageW(FORMAT_MESSAGE_ALLOCATE_BUFFER | FORMAT_MESSAGE_FROM_SYSTEM | FORMAT_MESSAGE_IGNORE_INSERTS,
                   nullptr, DWORD(code), 0, reinterpret_cast<wchar_t*>(&text), 0, nullptr);
    QString s = text ? QString::fromWCharArray(text).trimmed() : QString("Socket error %1").arg(code);
    if (text) LocalFree(text);
    return s;
}

} // namespace
#endif

bool listen(QTcpServer* server, const QHostAddress& address, quint16 port, QString* error) {
#ifdef Q_OS_WIN
    static const bool wsaReady = [] { WSADATA d; return WSAStartup(MAKEWORD(2, 2), &d) == 0; }();
    Q_UNUSED(wsaReady);

    // Same address families as Qt: Any is dual-stack IPv6, IPv4 and IPv6 as given
    sockaddr_storage ss;
    std::memset(&ss, 0, sizeof ss);
    int len = 0;
    int family = AF_INET;
    bool dualStack = false;
    if (address == QHostAddress(QHostAddress::Any)) {
        family = AF_INET6;
        dualStack = true;
        auto* a = reinterpret_cast<sockaddr_in6*>(&ss);
        a->sin6_family = AF_INET6;
        a->sin6_port = htons(port);
        a->sin6_addr = in6addr_any;
        len = sizeof(sockaddr_in6);
    } else if (address.protocol() == QAbstractSocket::IPv4Protocol) {
        auto* a = reinterpret_cast<sockaddr_in*>(&ss);
        a->sin_family = AF_INET;
        a->sin_port = htons(port);
        a->sin_addr.s_addr = htonl(address.toIPv4Address());
        len = sizeof(sockaddr_in);
    } else if (address.protocol() == QAbstractSocket::IPv6Protocol) {
        family = AF_INET6;
        auto* a = reinterpret_cast<sockaddr_in6*>(&ss);
        a->sin6_family = AF_INET6;
        a->sin6_port = htons(port);
        const Q_IPV6ADDR ip = address.toIPv6Address();
        std::memcpy(&a->sin6_addr, &ip, sizeof ip);
        a->sin6_scope_id = address.scopeId().toULong();
        len = sizeof(sockaddr_in6);
    } else {
        if (error) *error = QStringLiteral("Unsupported address %1").arg(address.toString());
        return false;
    }

    SOCKET s = WSASocketW(family, SOCK_STREAM, IPPROTO_TCP, nullptr, 0,
                          WSA_FLAG_OVERLAPPED | WSA_FLAG_NO_HANDLE_INHERIT);
    if (s == INVALID_SOCKET) {
        if (error) *error = socketError(WSAGetLastError());
        return false;
    }
    const BOOL on = TRUE;
    const DWORD v6only = dualStack ? 0 : 1;
    if (setsockopt(s, SOL_SOCKET, SO_EXCLUSIVEADDRUSE, reinterpret_cast<const char*>(&on), sizeof on) != 0
        || (family == AF_INET6
            && setsockopt(s, IPPROTO_IPV6, IPV6_V6ONLY, reinterpret_cast<const char*>(&v6only), sizeof v6only) != 0)
        || bind(s, reinterpret_cast<const sockaddr*>(&ss), len) != 0
        || ::listen(s, SOMAXCONN) != 0) {
        const int code = WSAGetLastError();
        closesocket(s);
        if (error) *error = socketError(code);
        return false;
    }
    if (!server->setSocketDescriptor(qintptr(s))) {
        if (error) *error = server->errorString();
        closesocket(s);
        return false;
    }
    if (error) error->clear();
    return true;
#else
    if (!server->listen(address, port)) {
        if (error) *error = server->errorString();
        return false;
    }
    if (error) error->clear();
    return true;
#endif
}

QTcpServer* ipv6Twin(QObject* parent, const QHostAddress& address, quint16 port) {
    if (address != QHostAddress(QHostAddress::LocalHost)) return nullptr;
    auto* s = new QTcpServer(parent);
    if (!listen(s, QHostAddress::LocalHostIPv6, port)) {
        delete s;
        return nullptr;
    }
    return s;
}

bool portHasListener(quint16 port) {
#ifdef Q_OS_WIN
    {
        ULONG size = 0;
        GetTcpTable(nullptr, &size, FALSE);
        std::vector<char> buf(size + 4096);
        size = ULONG(buf.size());
        auto* t = reinterpret_cast<MIB_TCPTABLE*>(buf.data());
        if (GetTcpTable(t, &size, FALSE) == NO_ERROR)
            for (DWORD i = 0; i < t->dwNumEntries; ++i)
                if (t->table[i].dwState == MIB_TCP_STATE_LISTEN && ntohs(u_short(t->table[i].dwLocalPort)) == port)
                    return true;
    }
    {
        ULONG size = 0;
        GetTcp6Table(nullptr, &size, FALSE);
        std::vector<char> buf(size + 4096);
        size = ULONG(buf.size());
        auto* t = reinterpret_cast<MIB_TCP6TABLE*>(buf.data());
        if (GetTcp6Table(t, &size, FALSE) == NO_ERROR)
            for (DWORD i = 0; i < t->dwNumEntries; ++i)
                if (t->table[i].State == MIB_TCP_STATE_LISTEN && ntohs(u_short(t->table[i].dwLocalPort)) == port)
                    return true;
    }
    return false;
#else
    Q_UNUSED(port);
    return false;
#endif
}

} // namespace tcplisten
