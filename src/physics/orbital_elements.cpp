#include "physics/orbital_elements.hpp"
#include "physics/constants.hpp"
#include <algorithm>
#include <cmath>
#include <limits>

namespace gs {

namespace {

constexpr double kTwoPi = 6.2831853071795864769;
constexpr double kMassRatioGuard = 0.01;
constexpr double kPerturbationWarn = 0.01;

const Body* findBody(const World& w, std::uint64_t id) {
    for (const auto& b : w.bodies)
        if (b.id == id) return &b;
    return nullptr;
}

// Softened acceleration of `target` caused by `source` (same pair formula as World).
glm::dvec3 accelerationFrom(const Body& source, const Body& target, const WorldConfig& cfg) {
    const glm::dvec3 d = source.position - target.position;
    const double r2 = glm::dot(d, d);
    const double eps = pairSoftening(source, target, cfg);
    const double denom = std::pow(r2 + eps * eps, 1.5);
    return (G * source.mass / denom) * d;
}

struct DominantInfo {
    std::uint64_t id = 0;
    double accel = 0.0;
    bool ambiguous = false;
};

DominantInfo dominantForState(const World& w, const glm::dvec3& pos,
                              double mass, double density, std::uint64_t excludeId) {
    Body probe;
    probe.position = pos;
    probe.mass = mass;
    probe.density = density;
    DominantInfo out;
    std::vector<std::pair<std::uint64_t, double>> accels;
    for (const auto& b : w.bodies) {
        if (b.ghost || b.id == excludeId) continue;
        const double a = glm::length(accelerationFrom(b, probe, w.config));
        if (std::isfinite(a)) accels.emplace_back(b.id, a);
    }
    if (accels.empty()) return out;
    auto best = std::max_element(accels.begin(), accels.end(),
                                 [](const auto& l, const auto& r) { return l.second < r.second; });
    out.id = best->first;
    out.accel = best->second;
    if (out.accel > 0.0) {
        for (const auto& [id, a] : accels)
            if (id != out.id && a >= 0.9 * out.accel) { out.ambiguous = true; break; }
    }
    return out;
}

DominantInfo dominantInfo(const World& w, std::uint64_t bodyId) {
    const Body* target = findBody(w, bodyId);
    if (!target) return {};
    return dominantForState(w, target->position, target->mass, target->density, bodyId);
}

bool finiteVec(const glm::dvec3& v) {
    return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z);
}

// Pick a stable prograde tangent perpendicular to r, preserving the orbital plane.
glm::dvec3 progradeTangent(const glm::dvec3& r, const glm::dvec3& vRel) {
    const glm::dvec3 h = glm::cross(r, vRel);
    glm::dvec3 axis = (glm::length(h) > 1e-12) ? glm::normalize(h) : glm::dvec3(0, 1, 0);
    if (glm::length(glm::cross(axis, r)) < 1e-12) axis = glm::dvec3(1, 0, 0);
    return glm::normalize(glm::cross(axis, r));
}

} // namespace

double OrbitalAnalyzer::circularSpeed(double mu, double r) {
    if (mu <= 0.0 || r <= 0.0) return 0.0;
    return std::sqrt(mu / r);
}

double OrbitalAnalyzer::escapeSpeed(double mu, double r) {
    if (mu <= 0.0 || r <= 0.0) return 0.0;
    return std::sqrt(2.0 * mu / r);
}

std::uint64_t OrbitalAnalyzer::dominantAttractor(const World& w, std::uint64_t bodyId) const {
    return dominantInfo(w, bodyId).id;
}

OrbitalElements OrbitalAnalyzer::compute(const World& w, std::uint64_t bodyId,
                                         std::uint64_t primaryId) const {
    OrbitalElements out;
    const Body* target = findBody(w, bodyId);
    if (!target) return out;

    const DominantInfo dom = dominantInfo(w, bodyId);
    if (primaryId == 0) primaryId = dom.id;
    const Body* primary = findBody(w, primaryId);
    if (!primary || primaryId == bodyId) return out;

    const glm::dvec3 r = target->position - primary->position;
    const glm::dvec3 v = target->velocity - primary->velocity;
    const double rMag = glm::length(r);
    const double mu = G * (primary->mass + target->mass);
    if (rMag <= 0.0 || mu <= 0.0 || !finiteVec(r) || !finiteVec(v)) return out;

    const glm::dvec3 h = glm::cross(r, v);
    const double hMag = glm::length(h);
    const double v2 = glm::dot(v, v);
    const double specificEnergy = 0.5 * v2 - mu / rMag;
    const glm::dvec3 eVec = (glm::cross(v, h) / mu) - (r / rMag);
    const double e = glm::length(eVec);

    out.primaryId = primaryId;
    out.mu = mu;
    out.specificEnergy = specificEnergy;
    out.specificAngularMomentum = hMag;
    out.e = e;

    if (specificEnergy < 0.0) {
        out.a = -mu / (2.0 * specificEnergy);
        out.T = kTwoPi * std::sqrt(std::pow(out.a, 3) / mu);
    } else {
        out.a = 0.0;   // parabolic or hyperbolic: no semi-major axis or period
        out.T = 0.0;
    }
    out.valid = std::isfinite(specificEnergy) && std::isfinite(e) &&
                std::isfinite(out.a) && std::isfinite(out.T);

    // Project convention: orbital plane is x-z, +y is the polar axis (prograde
    // orbits have h = +y), matching src/physics/scene.cpp circularOrbit().
    if (hMag > 1e-12) {
        out.i = std::acos(std::clamp(h.y / hMag, -1.0, 1.0));
        const glm::dvec3 node = glm::cross(glm::dvec3(0, 1, 0), h);   // (h.z, 0, -h.x)
        const double nodeMag = glm::length(node);
        if (nodeMag > 1e-12 && std::sin(out.i) > 1e-12) {
            out.Omega = std::atan2(-node.z, node.x);
            const double cosOmega = glm::dot(node, eVec) / nodeMag;
            const double sinOmega = glm::dot(glm::cross(node, eVec), h) / (nodeMag * hMag);
            if (e > 1e-12) out.omega = std::atan2(sinOmega, cosOmega);
        }
    }

    const double primaryAccel = glm::length(accelerationFrom(*primary, *target, w.config));
    double thirdAccel = 0.0;
    for (const auto& b : w.bodies) {
        if (b.ghost || b.id == bodyId || b.id == primaryId) continue;
        thirdAccel = std::max(thirdAccel, glm::length(accelerationFrom(b, *target, w.config)));
    }
    out.perturbationRatio = (primaryAccel > 0.0) ? thirdAccel / primaryAccel : 0.0;
    out.weakTwoBody = dom.ambiguous || (dom.id != primaryId) ||
                      (out.perturbationRatio > kPerturbationWarn) ||
                      (target->mass / primary->mass > kMassRatioGuard);
    return out;
}

ConicPrediction OrbitalAnalyzer::predict(const World& w, const Body& ghost,
                                         std::uint64_t primaryId) const {
    ConicPrediction out;
    if (primaryId == 0)
        primaryId = dominantForState(w, ghost.position, ghost.mass, ghost.density, ghost.id).id;
    const Body* primary = findBody(w, primaryId);
    if (!primary || primary->id == ghost.id) {
        out.invalidReason = "no dominant attractor";
        return out;
    }
    if (ghost.mass > kMassRatioGuard * primary->mass) {
        out.invalidReason = "two-body prediction not valid for this mass ratio";
        return out;
    }

    const glm::dvec3 r = ghost.position - primary->position;
    const glm::dvec3 vRel = ghost.velocity - primary->velocity;
    const double rMag = glm::length(r);
    const double mu = G * (primary->mass + ghost.mass);
    const double eps = pairSoftening(*primary, ghost, w.config);
    if (rMag <= 0.0 || mu <= 0.0 || !finiteVec(r) || !finiteVec(vRel)) {
        out.invalidReason = "no dominant attractor";
        return out;
    }
    if (rMag <= primary->radius() + ghost.radius()) {
        out.invalidReason = "ghost overlaps primary";
        return out;
    }

    out.vCirc = circularSpeed(mu, rMag);
    out.vEscape = escapeSpeed(mu, rMag);
    const double v2 = glm::dot(vRel, vRel);
    const double specE = 0.5 * v2 - mu / rMag;
    const glm::dvec3 h = glm::cross(r, vRel);
    out.e = glm::length((glm::cross(vRel, h) / mu) - (r / rMag));
    out.a = (specE < 0.0) ? (-mu / (2.0 * specE)) : 0.0;

    // Leapfrog KDK in the primary frame with the same Plummer softening as World.
    const double period = (out.a > 0.0) ? kTwoPi * std::sqrt(std::pow(out.a, 3) / mu) : 0.0;
    const double vChar = std::max(std::sqrt(v2), std::sqrt(mu / rMag));
    const double span = (period > 0.0 && std::isfinite(period))
        ? period : 4.0 * rMag / vChar;
    if (!(span > 0.0) || !std::isfinite(span)) {
        out.invalidReason = "unbounded preview";
        return out;
    }
    const int steps = (out.e > 0.3 && period > 0.0)
        ? std::clamp(int(256.0 * (1.0 + out.e)), 256, 1024) : 256;
    const double dt = span / double(steps);
    out.points.reserve(std::size_t(steps) + 1);
    out.points.push_back(r);

    glm::dvec3 pos = r;
    glm::dvec3 vel = vRel;
    auto accel = [&](const glm::dvec3& p) {
        const double p2 = glm::dot(p, p);
        return (-mu / std::pow(p2 + eps * eps, 1.5)) * p;
    };
    glm::dvec3 acc = accel(pos);
    bool completed = true;
    for (int s = 0; s < steps; ++s) {
        vel += 0.5 * dt * acc;
        pos += dt * vel;
        acc = accel(pos);
        vel += 0.5 * dt * acc;
        if (!finiteVec(pos) || !finiteVec(vel)) { completed = false; break; }
        out.points.push_back(pos);
    }
    out.valid = completed;
    return out;
}

bool OrbitalAnalyzer::snapVelocity(Body& b, const World& w, SnapKind kind,
                                   std::uint64_t primaryId) const {
    if (primaryId == 0)
        primaryId = dominantForState(w, b.position, b.mass, b.density, b.id).id;
    const Body* primary = findBody(w, primaryId);
    if (!primary || primary->id == b.id) return false;
    if (b.mass > kMassRatioGuard * primary->mass) return false;

    const glm::dvec3 r = b.position - primary->position;
    const double rMag = glm::length(r);
    const double mu = G * (primary->mass + b.mass);
    if (rMag <= 0.0 || mu <= 0.0) return false;

    const double v = (kind == SnapKind::Circular)
        ? circularSpeed(mu, rMag) : escapeSpeed(mu, rMag);
    const glm::dvec3 tangent = progradeTangent(r, b.velocity - primary->velocity);
    b.velocity = primary->velocity + tangent * v;
    return true;
}

} // namespace gs
