#include "StepImporter.h"
#include "StepBackend.h"
#include "../scene/SceneGraph.h"
#include <QMatrix4x4>
#include <QFileInfo>
#include <algorithm>
#include <chrono>
#include <cmath>

// Reading the file is StepOcct's (src/import/occt), reached through
// StepBackend, which knows whether OCCT is compiled in, loaded from the
// MotionStudioStep plugin, or missing.

namespace StepImporter {

bool available() { return StepBackend::available(); }

bool importFile(const QString& path, Part& rootOut, QString& errorOut, const ProgressFn& progress) {
    return StepBackend::importFile(path, rootOut, errorOut, progress);
}

void applyUpAxis(Part& root, UpAxis up) {
    if (up == UpAxis::Y) return;
    QMatrix4x4 local;
    local.translate(root.position);
    local.rotate(root.rotationDeg.x(), 1, 0, 0);
    local.rotate(root.rotationDeg.y(), 0, 1, 0);
    local.rotate(root.rotationDeg.z(), 0, 0, 1);
    QMatrix4x4 upright;
    upright.rotate(-90, 1, 0, 0);   // CAD +Z becomes +Y, CAD +Y becomes -Z
    const Transform t = SceneGraph::toTransform(upright * local);
    root.position = t.position;
    root.rotationDeg = t.rotation;
}

int addToScene(SceneGraph& scene, const Part& part, int parentId) {
    const int id = scene.addObject(part.name.isEmpty() ? QString("Part") : part.name, PrimitiveType::ImportedMesh, parentId);
    if (SceneObject* o = scene.getObject(id)) {
        o->transform.position = part.position;
        o->transform.rotation = part.rotationDeg;
        o->transform.scale    = {1, 1, 1};
        o->mesh               = part.mesh;
        o->color              = part.color;
    }
    for (const Part& c : part.children) addToScene(scene, c, id);
    emit scene.objectChanged(id);
    return id;
}

Estimator::Estimator(qint64 fileBytes, const Rates& rates)
    : m_bytes(std::max<qint64>(fileBytes, 1)), m_rates(rates) {}

double Estimator::expectedRead() const {
    return std::max(0.05, m_rates.readSecPerMB * double(m_bytes) / (1024.0 * 1024.0));
}

void Estimator::update(const Progress& p, double now) {
    using S = Progress::Stage;
    m_now = std::max(m_now, now);
    if (p.stage != S::Reading && m_readEnd < 0) m_readEnd = m_now;
    if (p.stage == S::Meshing && m_translateEnd < 0) {
        m_translateEnd = m_now;
        m_meshFracSince = m_now;
    }
    if (p.stage == S::Meshing && p.stageFraction > m_meshFrac + 1e-3) {
        m_meshFrac = p.stageFraction;
        m_meshFracSince = m_now;
    }

    // Expected length of each stage: measured once it's over, guessed from
    // the rates before. A stage running past its guess is assumed 90% done.
    bool overdue = false;
    auto guessed = [&](double start, double guess) {
        const double spent = m_now - start;
        if (spent > guess) overdue = true;
        return std::max(guess, spent / 0.9);
    };
    double read, translate, mesh;
    bool stalled = false;
    if (m_readEnd < 0) {
        read = guessed(0.0, expectedRead());
        translate = read * m_rates.translateRatio;
        mesh = read * m_rates.meshRatio;
    } else if (m_translateEnd < 0) {
        read = m_readEnd;
        translate = guessed(m_readEnd, read * m_rates.translateRatio);
        mesh = read * m_rates.meshRatio;
    } else {
        read = m_readEnd;
        translate = m_translateEnd - m_readEnd;
        const double spent = m_now - m_translateEnd;
        const double still = m_now - m_meshFracSince;   // since the fraction last moved
        stalled = still > 2.0;
        if (m_meshFrac > 0.05 && spent > 0.25)
            // Extrapolate; while stuck, expect at least as long again as it's
            // been stuck (so the estimate grows instead of claiming "1 s left")
            mesh = spent + std::max(spent / m_meshFrac - spent, stalled ? still : 0.0);
        else
            mesh = guessed(m_translateEnd, read * m_rates.meshRatio);
    }
    const double total = read + translate + mesh;
    m_left = std::max(0.0, total - m_now);
    m_fraction = std::clamp(std::max(m_fraction, m_now / total), 0.0, 0.99);
    m_confident = m_now >= 1.0 && !overdue && !stalled;
}

Estimator::Rates Estimator::learn(double now) const {
    Rates r = m_rates;
    if (m_readEnd <= 0.05 || m_translateEnd < m_readEnd || now < m_translateEnd) return r;
    const double read = m_readEnd;
    const double mb = std::max(0.01, double(m_bytes) / (1024.0 * 1024.0));
    // Half the old rate, half this import's, so one odd file doesn't skew it
    r.readSecPerMB   = 0.5 * r.readSecPerMB   + 0.5 * read / mb;
    r.translateRatio = 0.5 * r.translateRatio + 0.5 * (m_translateEnd - m_readEnd) / read;
    r.meshRatio      = 0.5 * r.meshRatio      + 0.5 * (now - m_translateEnd) / read;
    return r;
}

} // namespace StepImporter
