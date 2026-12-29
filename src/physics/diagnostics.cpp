#include "physics/diagnostics.hpp"
#include "physics/constants.hpp"
#include "physics/orbital_elements.hpp"
#include <algorithm>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <sstream>

namespace gs {

namespace {

const Body* findBody(const World& w, std::uint64_t id) {
    for (const auto& b : w.bodies)
        if (b.id == id) return &b;
    return nullptr;
}

std::string finiteField(double v) {
    if (!std::isfinite(v)) return {};
    std::ostringstream os;
    os << std::setprecision(17) << v;
    return os.str();
}

} // namespace

double totalEnergy(const World& w) {
    double kinetic = 0.0;
    double potential = 0.0;
    const auto& bodies = w.bodies;
    for (std::size_t i = 0; i < bodies.size(); ++i) {
        const Body& a = bodies[i];
        if (a.ghost) continue;
        kinetic += 0.5 * a.mass * glm::dot(a.velocity, a.velocity);
        for (std::size_t j = i + 1; j < bodies.size(); ++j) {
            const Body& b = bodies[j];
            if (b.ghost) continue;
            const double r2 = glm::dot(a.position - b.position, a.position - b.position);
            const double eps = pairSoftening(a, b, w.config);
            potential -= G * a.mass * b.mass / std::sqrt(r2 + eps * eps);
        }
    }
    return kinetic + potential;
}

glm::dvec3 totalAngularMomentumVector(const World& w) {
    glm::dvec3 L(0.0);
    for (const auto& b : w.bodies)
        if (!b.ghost) L += b.mass * glm::cross(b.position, b.velocity);
    return L;
}

double Diagnostics::totalAngularMomentum(const World& w) const {
    return glm::length(totalAngularMomentumVector(w));
}

void Diagnostics::reset() {
    history.clear();
    E0_ = 0.0;
    L0_ = 0.0;
    auditValid_ = true;
}

void Diagnostics::begin(const World& w, std::uint64_t selectedId, DiagnosticConfig cfg) {
    cfg_ = cfg;
    reset();
    E0_ = gs::totalEnergy(w);
    L0_ = totalAngularMomentum(w);
    double kinetic = 0.0;
    for (const auto& b : w.bodies)
        if (!b.ghost) kinetic += std::abs(0.5 * b.mass * glm::dot(b.velocity, b.velocity));
    // A near-zero total energy (e.g. unbound hyperbolic pair) makes relative drift meaningless.
    auditValid_ = std::abs(E0_) >= 1e-12 * kinetic;
    sample(w, selectedId, 0);
}

void Diagnostics::sample(const World& w, std::uint64_t selectedId, std::uint64_t dominantId) {
    const double E = gs::totalEnergy(w);
    const double L = totalAngularMomentum(w);
    DiagnosticSample s;
    s.t = w.simTime;
    s.E = E;
    s.L = L;
    s.dE_rel = (E - E0_) / std::max(std::abs(E0_), 1e-30);
    s.dL_rel = (L - L0_) / std::max(std::abs(L0_), 1e-30);

    bool grabbed = false;
    for (const auto& b : w.bodies)
        if (b.grabbed) { grabbed = true; break; }

    OrbitalAnalyzer analyzer;
    const Body* sel = findBody(w, selectedId);
    if (sel) {
        if (dominantId == 0) dominantId = analyzer.dominantAttractor(w, selectedId);
        const Body* primary = findBody(w, dominantId);
        if (primary && primary->id != selectedId) {
            s.sep = glm::length(sel->position - primary->position);
            s.speed = glm::length(sel->velocity - primary->velocity);
            const OrbitalElements el = analyzer.compute(w, selectedId, dominantId);
            if (el.valid) { s.a = el.a; s.e = el.e; s.T = el.T; }
        }
    }

    const bool finiteAll =
        std::isfinite(s.t) && std::isfinite(s.E) && std::isfinite(s.L) &&
        std::isfinite(s.dE_rel) && std::isfinite(s.dL_rel) &&
        std::isfinite(s.sep) && std::isfinite(s.speed) &&
        std::isfinite(s.a) && std::isfinite(s.e) && std::isfinite(s.T);
    s.auditValid = auditValid_ && !grabbed && finiteAll;

    history.push_back(s);
    if (cfg_.maxHistory > 0 && history.size() > cfg_.maxHistory)
        history.erase(history.begin(), history.end() - std::ptrdiff_t(cfg_.maxHistory));
}

void Diagnostics::rebaseHistory(const World& w, std::uint64_t selectedId, double upToTime) {
    // The checkpoint state becomes the new zero-drift baseline, so both the kept
    // samples and the appended sample share the same reference energy and angular momentum.
    E0_ = totalEnergy(w);
    L0_ = totalAngularMomentum(w);
    double kinetic = 0.0;
    for (const auto& b : w.bodies)
        if (!b.ghost) kinetic += std::abs(0.5 * b.mass * glm::dot(b.velocity, b.velocity));
    auditValid_ = std::abs(E0_) >= 1e-12 * kinetic;
    std::vector<DiagnosticSample> kept;
    for (const auto& s : history)
        if (s.t <= upToTime) kept.push_back(s);
    for (auto& s : kept) {
        s.dE_rel = (s.E - E0_) / std::max(std::abs(E0_), 1e-30);
        s.dL_rel = (s.L - L0_) / std::max(std::abs(L0_), 1e-30);
    }
    history = std::move(kept);
    sample(w, selectedId);
}

double Diagnostics::maxAbsDRel() const {
    double m = 0.0;
    for (const auto& s : history)
        if (s.auditValid) m = std::max(m, std::abs(s.dE_rel));
    return m;
}

double Diagnostics::maxAbsLRel() const {
    double m = 0.0;
    for (const auto& s : history)
        if (s.auditValid) m = std::max(m, std::abs(s.dL_rel));
    return m;
}

std::string Diagnostics::csvHeader(const CsvMetadata& meta) {
    std::ostringstream os;
    os << std::setprecision(17)
       << "# G " << meta.G << "\n"
       << "# dt " << meta.dt << "\n"
       << "# softening_frac " << meta.softeningFrac << "\n"
       << "# softening_floor " << meta.softeningFloor << "\n"
       << "# solver " << meta.solver << "\n"
       << "# theta " << meta.theta << "\n"
       << "# scenario " << meta.scenario << "\n"
       << "# column_names t_s,E_J,dE_rel,L_kgm2s,dL_rel,sep_m,speed_ms,a_m,e,T_s\n"
       << "t_s,E_J,dE_rel,L_kgm2s,dL_rel,sep_m,speed_ms,a_m,e,T_s\n";
    return os.str();
}

bool Diagnostics::writeCsv(const std::filesystem::path& file, const CsvMetadata& meta) const {
    std::ofstream out(file, std::ios::out | std::ios::binary);
    if (!out) return false;
    out << csvHeader(meta);
    for (const auto& s : history) {
        out << finiteField(s.t) << ','
            << finiteField(s.E) << ','
            << finiteField(s.dE_rel) << ','
            << finiteField(s.L) << ','
            << finiteField(s.dL_rel) << ','
            << finiteField(s.sep) << ','
            << finiteField(s.speed) << ','
            << finiteField(s.a) << ','
            << finiteField(s.e) << ','
            << finiteField(s.T) << '\n';
        if (!out) return false;
    }
    return out.good();
}

} // namespace gs
