// The robot API's methods that need the app window: screenshots and the
// camera, section view, undo/redo, panels and video export. motionstudio-server
// answers them with not_available.
#include "MainWindow.h"
#include "io/ApiCommon.h"
#include "io/ApiServer.h"
#include "physics/SimulationEngine.h"
#include "scene/SceneQuery.h"
#include "scene/UndoManager.h"
#include "ui/VideoExport.h"
#include "viewport/Viewport.h"
#include <QActionGroup>
#include <QBuffer>
#include <QDir>
#include <QDockWidget>
#include <QFileInfo>
#include <QJsonArray>
#include <cmath>

using namespace apicommon;

namespace {
constexpr double kMmPerM = 1000.0;

QString axisName(int a) { return a == 0 ? "x" : a == 1 ? "y" : "z"; }

// Width × height from the params, else the viewport's shape at most `cap` wide
QSize sizeParam(const QJsonObject& p, QSize view, int cap) {
    if (view.width() < 2 || view.height() < 2) view = QSize(1280, 720);
    QSize s = view;
    if (s.width() > cap) s = QSize(cap, std::max(2, int(std::lround(double(cap) * view.height() / view.width()))));
    if (given(p, "width") || given(p, "height")) {
        const int w = int(number(p, "width", 0)), h = int(number(p, "height", 0));
        if (w && h) s = QSize(w, h);
        else if (w) s = QSize(w, std::max(2, int(std::lround(double(w) * view.height() / view.width()))));
        else s = QSize(std::max(2, int(std::lround(double(h) * view.width() / view.height()))), h);
    }
    if (s.width() < 16 || s.height() < 16 || s.width() > 7680 || s.height() > 4320)
        fail("bad_request", "the size is 16 … 7680 × 16 … 4320 pixels");
    return s;
}
} // namespace

void MainWindow::registerApiMethods() {
    using Call = ApiServer::Call;
    auto add = [this](const QString& name, std::function<QJsonValue(const QJsonObject&, Call&)> fn) {
        m_api->registerMethod(name, [fn](ApiServer*, const QJsonObject& p, Call& c) { return fn(p, c); });
    };
    auto cameraJson = [this] {
        const Camera& cam = m_viewport->camera();
        return QJsonObject{{"target", vecJson(cam.target())},
                           {"distance", roundMm(cam.distance() * kMmPerM)},
                           {"eye", vecJson(cam.position())},
                           {"direction", vecJson(cam.forward(), 1.0)},
                           {"up", vecJson(cam.up(), 1.0)},
                           {"projection", cam.projection() == Camera::Projection::Perspective ? "perspective" : "orthographic"}};
    };

    add("view.screenshot", [this](const QJsonObject& p, Call&) -> QJsonValue {
        const QSize view = m_viewport->size() * m_viewport->devicePixelRatioF();
        const QSize size = sizeParam(p, view, 1280);
        const QImage img = m_viewport->renderImage(size, flag(p, "fit", false));
        if (img.isNull()) fail("io_error", "the viewport could not render an image of that size");
        QJsonObject o{{"width", img.width()}, {"height", img.height()}, {"mimeType", "image/png"}};
        if (given(p, "path")) {
            const QString path = text(p, "path");
            if (!img.save(path, "PNG")) fail("io_error", "could not save " + path);
            o["path"] = QFileInfo(path).absoluteFilePath();
        }
        if (!given(p, "path") || flag(p, "inline", false)) {
            QByteArray png;
            QBuffer buf(&png);
            buf.open(QIODevice::WriteOnly);
            img.save(&buf, "PNG");
            o["data"] = QString::fromLatin1(png.toBase64());
        }
        return o;
    });

    add("view.camera", [this, cameraJson](const QJsonObject& p, Call&) -> QJsonValue {
        Camera& cam = m_viewport->camera();
        const bool hasEye = given(p, "eye"), hasTarget = given(p, "target");
        if (hasTarget) cam.setTarget(readVec(p, "target") / kMmPerM);
        QVector3D dir;
        if (hasEye) {
            const QVector3D eye = readVec(p, "eye") / kMmPerM;
            dir = cam.target() - eye;
            if (dir.length() < 1e-6f) fail("bad_request", "the eye is on the target");
            cam.setDistance(dir.length());
        }
        if (given(p, "direction")) dir = readVec(p, "direction");
        if (!dir.isNull()) {
            QVector3D up = given(p, "up") ? readVec(p, "up").normalized() : QVector3D(0, 1, 0);
            if (std::fabs(QVector3D::dotProduct(dir.normalized(), up)) > 0.999f) up = QVector3D(0, 0, -1);
            cam.setRotation(Camera::lookRotation(-dir.normalized(), up));
        }
        if (given(p, "distance")) {
            const double d = number(p, "distance", 0);
            if (d <= 0) fail("bad_request", "\"distance\" is positive (mm)");
            cam.setDistance(float(d / kMmPerM));
        }
        if (given(p, "projection")) {
            const QString want = text(p, "projection").toLower();
            QAction* hit = nullptr;
            for (QAction* a : m_projectionGroup->actions()) if (a->data().toString() == want) hit = a;
            if (!hit) fail("bad_request", "\"projection\" is orthographic or perspective");
            hit->trigger();
        }
        m_viewport->applyCamera();
        return cameraJson();
    });

    add("view.fit", [this, cameraJson](const QJsonObject& p, Call&) -> QJsonValue {
        QStringList names;
        if (p.value("objects").isArray()) for (const QJsonValue& v : p.value("objects").toArray()) names << v.toString();
        else if (given(p, "object")) names << text(p, "object");
        if (names.isEmpty()) {
            m_viewport->fitAll();
            return cameraJson();
        }
        constexpr float inf = std::numeric_limits<float>::max();
        QVector3D lo(inf, inf, inf), hi(-inf, -inf, -inf);
        for (const QString& n : names) {
            int id = -1;
            // Names, paths and #ids, as everywhere in the API
            for (const auto& [oid, o] : m_scene->allObjects())
                if (n == "#" + QString::number(oid) || ApiServer::pathOf(*m_scene, oid) == n) { id = oid; break; }
            if (id == -1) {
                int matches = 0;
                for (const auto& [oid, o] : m_scene->allObjects()) if (o.name == n) { id = oid; ++matches; }
                if (matches > 1) fail("ambiguous", QString("%1 objects are called \"%2\": use its path").arg(matches).arg(n));
            }
            if (id == -1) fail("not_found", QString("there is no object \"%1\"").arg(n));
            std::vector<int> ids;
            collect(*m_scene, id, ids);
            for (int i : ids) {
                const scenequery::Obb b = scenequery::worldBox(*m_scene, i);
                if (b.half.isNull()) continue;
                for (int k = 0; k < 8; ++k) {
                    const QVector3D c = b.center + b.axis[0] * b.half.x() * (k & 1 ? 1 : -1)
                                        + b.axis[1] * b.half.y() * (k & 2 ? 1 : -1) + b.axis[2] * b.half.z() * (k & 4 ? 1 : -1);
                    lo = QVector3D(std::min(lo.x(), c.x()), std::min(lo.y(), c.y()), std::min(lo.z(), c.z()));
                    hi = QVector3D(std::max(hi.x(), c.x()), std::max(hi.y(), c.y()), std::max(hi.z(), c.z()));
                }
            }
            if (lo.x() > hi.x()) {   // a frame without geometry: around its origin
                const QVector3D o = m_scene->worldTransform(id).column(3).toVector3D();
                lo = o - QVector3D(0.1f, 0.1f, 0.1f);
                hi = o + QVector3D(0.1f, 0.1f, 0.1f);
            }
        }
        m_viewport->frameBox(lo, hi);
        return cameraJson();
    });

    add("view.preset", [this, cameraJson](const QJsonObject& p, Call&) -> QJsonValue {
        if (!m_viewport->lookFrom(text(p, "view")))
            fail("bad_request", "\"view\" is front, back, top, bottom, left, right or home");
        return cameraJson();
    });

    add("view.projection", [this, cameraJson](const QJsonObject& p, Call&) -> QJsonValue {
        if (given(p, "projection")) {
            const QString want = text(p, "projection").toLower();
            QAction* hit = nullptr;
            for (QAction* a : m_projectionGroup->actions()) if (a->data().toString() == want) hit = a;
            if (!hit) fail("bad_request", "\"projection\" is orthographic or perspective");
            hit->trigger();
        }
        return cameraJson();
    });

    add("view.section", [this](const QJsonObject& p, Call&) -> QJsonValue {
        SectionPlane s = m_viewport->section();
        if (given(p, "axis")) {
            const QString a = text(p, "axis").toLower();
            if (a != "x" && a != "y" && a != "z") fail("bad_request", "\"axis\" is x, y or z");
            s.axis = a == "x" ? 0 : a == "y" ? 1 : 2;
        }
        if (given(p, "position")) s.position = float(number(p, "position", 0) / kMmPerM);
        if (given(p, "flip")) s.flip = flag(p, "flip", false);
        s.enabled = given(p, "enabled") ? flag(p, "enabled", false) : (given(p, "axis") || given(p, "position") || s.enabled);
        m_viewport->setSection(s);
        return QJsonObject{{"enabled", s.enabled}, {"axis", axisName(s.axis)}, {"position", roundMm(s.position * kMmPerM)},
                           {"flip", s.flip}};
    });

    auto history = [this] {
        m_undo->flush();
        return QJsonObject{{"undo", m_undo->undoCount()}, {"redo", m_undo->redoCount()}, {"unsaved", m_dirty},
                           {"file", m_currentFile.isEmpty() ? QJsonValue() : QJsonValue(m_currentFile)}};
    };
    auto undoRedo = [this, history](bool undo) {
        return [this, history, undo](const QJsonObject& p, Call&) -> QJsonValue {
            if (m_sim->isActive()) fail("simulation_active", "reset the simulation (sim.reset) first");
            const int steps = std::clamp(int(number(p, "steps", 1)), 1, 100);
            int done = 0;
            for (int i = 0; i < steps; ++i) {
                if (undo ? !m_undo->canUndo() : !m_undo->canRedo()) break;
                undo ? m_undo->undo() : m_undo->redo();
                ++done;
            }
            if (!done) fail("bad_request", undo ? "there is nothing to undo" : "there is nothing to redo");
            QJsonObject o = history();
            o[undo ? "undone" : "redone"] = done;
            return o;
        };
    };
    add("edit.undo", undoRedo(true));
    add("edit.redo", undoRedo(false));
    add("edit.history", [history](const QJsonObject&, Call&) -> QJsonValue { return history(); });

    add("app.panel", [this](const QJsonObject& p, Call&) -> QJsonValue {
        const std::vector<std::pair<QString, QDockWidget*>> docks = {
            {"hierarchy", m_hierarchyDock}, {"properties", m_propertiesDock}, {"automation", m_automationDock},
            {"opcuaClient", m_opcuaClientDock}, {"agents", m_agentsDock}};
        if (given(p, "panel")) {
            const QString want = text(p, "panel");
            QDockWidget* dock = nullptr;
            bool known = false;
            for (const auto& [name, d] : docks) if (name.compare(want, Qt::CaseInsensitive) == 0) { dock = d; known = true; }
            if (!known) fail("bad_request", "\"panel\" is hierarchy, properties, automation, opcuaClient or agents");
            if (!dock && want.compare("opcuaClient", Qt::CaseInsensitive) == 0) {
                openOpcUaClient();
                dock = m_opcuaClientDock;
            }
            if (!dock && want.compare("agents", Qt::CaseInsensitive) == 0) {
                openAgents();
                dock = m_agentsDock;
            }
            if (dock && given(p, "visible")) {
                dock->setVisible(flag(p, "visible", true));
                if (!dock->isHidden()) dock->raise();
            }
        }
        QJsonObject o;   // again: opening a panel makes its dock
        for (const auto& [name, d] : std::vector<std::pair<QString, QDockWidget*>>{
                 {"hierarchy", m_hierarchyDock}, {"properties", m_propertiesDock}, {"automation", m_automationDock},
                 {"opcuaClient", m_opcuaClientDock}, {"agents", m_agentsDock}})
            o[name] = d && !d->isHidden();   // isVisible lags behind show()
        return o;
    });

    add("video.export", [this](const QJsonObject& p, Call&) -> QJsonValue {
        video::Job job;
        job.out = text(p, "path");
        const QString suffix = QFileInfo(job.out).suffix().toLower();
        job.kind = given(p, "format") ? text(p, "format").toLower() : suffix == "gif" ? "gif" : suffix == "mp4" ? "mp4" : "png";
        if (job.kind != "mp4" && job.kind != "gif" && job.kind != "png") fail("bad_request", "\"format\" is mp4, gif or png (a folder of frames)");
        if (job.kind != "png" && suffix != job.kind) job.out += "." + job.kind;
        job.fps = std::clamp(int(number(p, "fps", 30)), 1, 120);
        job.size = sizeParam(p, QSize(1920, 1080), 1920);
        job.fitScene = flag(p, "fit", true);
        const double duration = m_sim->recording().duration();
        job.from = number(p, "from", 0);
        job.to = number(p, "to", duration);
        const video::Result r = video::render(m_viewport, m_sim, job);
        if (!r.ok) fail("io_error", r.error.isEmpty() ? QString("the export stopped") : r.error);
        showStatus(QString("An agent exported %1 frames to %2").arg(r.frames).arg(QDir::toNativeSeparators(job.out)));
        return QJsonObject{{"path", QFileInfo(job.out).absoluteFilePath()}, {"format", job.kind}, {"frames", r.frames},
                           {"width", r.size.width()}, {"height", r.size.height()}, {"fps", job.fps}};
    });
}
