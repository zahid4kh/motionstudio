#pragma once
#include "Backend.h"
#include <QJsonValue>
#include <QPointer>
#include <map>

#include "io/ApiServer.h"

namespace mcp {

// The robot API in this process: requests go straight to an ApiServer (as an
// in-process peer), with no socket. The app's HTTP endpoint and the tests use it.
class LocalBackend : public Backend {
    Q_OBJECT
public:
    explicit LocalBackend(ApiServer* api, QObject* parent = nullptr);
    ~LocalBackend() override;

    void    call(const QString& method, const QJsonObject& params, Done done) override;
    bool    isConnected() const override { return bool(m_api); }
    QString describe() const override { return "this MotionStudio"; }
    void    setClientName(const QString& name) override;

private:
    QPointer<ApiServer> m_api;
    int       m_peer = 0;
    long long m_next = 1;
    std::map<long long, Done> m_waiting;
};

} // namespace mcp
