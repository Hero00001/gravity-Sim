#include "physics/world.hpp"
#include "physics/constants.hpp"
#include "physics/barnes_hut.hpp"
#include <algorithm>
#include <cmath>

namespace gs {

constexpr std::size_t kBarnesHutThreshold = 64;   // direct below/at 64, Barnes-Hut above

double pairSoftening(const Body& a, const Body& b, const WorldConfig& cfg) {
    return pairSoftening(a, b, cfg.softeningFrac, cfg.softeningFloor);
}

std::vector<glm::dvec3> NewtonianForceModel::accelerations(
    const std::vector<Body>& bodies, const WorldConfig& cfg) const {
    const std::size_t n = bodies.size();
    if (n < 2) return std::vector<glm::dvec3>(n, glm::dvec3(0.0));

    // One canonical pair-softening for both paths, so the forces do not
    // change when the solver swaps at the 64-body threshold. Barnes-Hut above it,
    // exact O(n²) at or below.
    if (n > kBarnesHutThreshold)
        return barnesHutAccelerations(bodies, theta, cfg.softeningFrac, cfg.softeningFloor);
    return directAccelerations(bodies, cfg.softeningFrac, cfg.softeningFloor);
}

void LeapfrogKDK::step(World& world, double dt) {
    world.stepCore(dt);
}

// Radius (world-units) the camera should frame by default: the distance that encloses
// most of the scene's real content, so bodies are visible without zooming in first.
// Uses the median body distance from the dominant mass rather than the scene's full
// reference radius (which for a solar system is set by the outermost planet and leaves
// the inner system a handful of pixels wide). Falls back to the reference radius when
// the scene is degenerate or the median estimate exceeds it.
double World::contentFramingRadiusUnits(double refRadiusUnits) const {
    if (bodies.size() < 2 || refRadiusUnits <= 0.0) return refRadiusUnits;
    std::size_t dominant = 0;
    for (std::size_t i = 1; i < bodies.size(); ++i)
        if (bodies[i].mass > bodies[dominant].mass) dominant = i;
    std::vector<double> dist;
    dist.reserve(bodies.size());
    double minOrbit = 0.0;
    for (std::size_t i = 0; i < bodies.size(); ++i) {
        if (i == dominant || bodies[i].ghost) continue;
        const double d = glm::length(bodies[i].position - bodies[dominant].position) / UNIT;
        if (d <= 0.0) continue;
        dist.push_back(d);
        if (minOrbit <= 0.0 || d < minOrbit) minOrbit = d;
    }
    if (dist.empty()) return refRadiusUnits;
    std::sort(dist.begin(), dist.end());
    const double median = dist[dist.size() / 2];
    double framing = median * 1.0;
    if (minOrbit > 0.0) framing = std::max(framing, minOrbit * 2.5);
    return std::clamp(framing, refRadiusUnits * 0.02, refRadiusUnits);
}

std::uint64_t World::spawn(const Body& b) {
    Body copy = b;
    copy.id = nextId++;
    bodies.push_back(copy);
    bodies.back().trail.setCap(config.trailCap);
    return copy.id;
}

bool World::removeById(std::uint64_t id) {
    for (auto it = bodies.begin(); it != bodies.end(); ++it) {
        if (it->id == id) { bodies.erase(it); return true; }
    }
    return false;
}

void World::setFixedStepMode(bool enabled) {
    if (fixedStepMode_ == enabled) return;
    fixedStepMode_ = enabled;
    accum_ = 0.0;   // adaptive advance() debt must not leak into replay
}

void World::reset() {
    bodies.clear();
    nextId = 1;
    simTime = 0.0;
    tick = 0;
    accum_ = 0.0;
    trailAccum_ = 0.0;
    paused = false;
    // fixedStepMode_ is deliberately preserved across reset() for replay restart.
}

std::vector<glm::dvec3> World::computeAccelerations() const {
    return forceModel->accelerations(bodies, config);
}

void World::step(double dt) {
    integrator->step(*this, dt);
}

void World::stepCore(double dt) {
    const std::size_t n = bodies.size();
    if (n < 2) { simTime += dt; ++tick; if (stepObserver) stepObserver(*this); return; }

    auto acc = computeAccelerations();
    for (std::size_t i = 0; i < n; ++i)
        if (!bodies[i].ghost && !bodies[i].grabbed) bodies[i].velocity += 0.5 * dt * acc[i];
    for (std::size_t i = 0; i < n; ++i)
        if (!bodies[i].ghost && !bodies[i].grabbed) bodies[i].position += dt * bodies[i].velocity;

    acc = computeAccelerations();
    for (std::size_t i = 0; i < n; ++i)
        if (!bodies[i].ghost && !bodies[i].grabbed) bodies[i].velocity += 0.5 * dt * acc[i];

    mergeOverlaps();
    simTime += dt;
    ++tick;
    if (stepObserver) stepObserver(*this);
}

int World::advance(double frameDeltaSeconds) {
    if (fixedStepMode()) return advanceFixed(frameDeltaSeconds);
    const double rawFd = frameDeltaSeconds;
    double fd = frameDeltaSeconds;
    if (fd > config.maxFrameDelta) fd = config.maxFrameDelta;
    if (fd < 0.0) fd = 0.0;

    if (paused) return 0;                    // no stepping, merging, or trail sampling

    // Advance exactly `fd * timeScale` sim-seconds, never more and never less, at any
    // frame rate and any time scale:
    //   * normally every sub-step is the preferred fixed size dtBase = SIM_DT * timeScale,
    //     which keeps ts = 1 bit-identical to a pure fixed-step integrator;
    //   * if the frame's debt exceeds what the step budget can pay at dtBase (a slow
    //     frame, or a big time scale), the sub-step size grows so the debt is still paid
    //     in full — the sim keeps the requested speed instead of silently running slow.
    // The old code always stepped a fixed SIM_DT and then *discarded* the backlog, so at
    // timeScale 1e4..1e6 the 8-step cap was hit every frame and the presets looked frozen.
    const double dtBase = SIM_DT * timeScale;
    const double owed = accum_ + fd * timeScale;

    // +1e-9 absorbs float error so an exact whole number of sub-steps (e.g. 8.0 at 60 fps)
    // is never truncated to 7 and leaked into the next frame.
    int steps = (dtBase > 0.0) ? int(owed / dtBase + 1e-9) : 0;   // whole sub-steps we can afford
    if (steps > config.maxStepsPerFrame) steps = config.maxStepsPerFrame;

    int n = 0;
    double dt = dtBase;
    if (steps > 0) {
        // Pay the whole debt with a larger sub-step only when the step budget binds.
        if (steps == config.maxStepsPerFrame && owed > steps * dtBase) dt = owed / double(steps);
        for (int i = 0; i < steps; ++i) step(dt);
        n = steps;
    }
    accum_ = owed - double(n) * dt;          // residue (< dtBase) carries into the next frame
    if (accum_ < 0.0) accum_ = 0.0;          // (capped case pays the debt exactly)

    if (n > 0) {
        trailAccum_ += rawFd;   // raw wall delta (pre-clamp) — wall-clock based, timeScale-independent
        if (trailAccum_ >= config.trailSampleDt) {
            for (auto& b : bodies)
                if (!b.ghost && !b.grabbed) b.trail.push(b.position);
            trailAccum_ = 0.0;
        }
    }
    return n;
}

int World::advanceFixed(double frameDeltaSeconds) {
    const double rawFd = frameDeltaSeconds;
    double fd = frameDeltaSeconds;
    if (fd > config.maxFrameDelta) fd = config.maxFrameDelta;
    if (fd < 0.0) fd = 0.0;
    if (paused) return 0;

    // Every tick is exactly SIM_DT. Clamp the quotient before casting to int (a high
    // timeScale would overflow INT_MAX and freeze the sim) and drop unpayable backlog
    // beyond one frame's budget so debt cannot grow without bound.
    const double maxDebt = double(config.maxStepsPerFrame) * SIM_DT;
    accum_ = std::min(std::max(0.0, accum_), maxDebt);   // defence in depth
    const double owed = accum_ + fd * timeScale;
    const double wanted = std::min<double>(owed / SIM_DT + 1e-9,
                                           double(config.maxStepsPerFrame));
    const int steps = int(wanted);

    for (int i = 0; i < steps; ++i) step(SIM_DT);
    accum_ = std::min(std::max(0.0, owed - double(steps) * SIM_DT), maxDebt);

    if (steps > 0) {
        trailAccum_ += rawFd;
        if (trailAccum_ >= config.trailSampleDt) {
            for (auto& b : bodies)
                if (!b.ghost && !b.grabbed) b.trail.push(b.position);
            trailAccum_ = 0.0;
        }
    }
    return steps;
}

void World::stepOnce() {
    step(SIM_DT);
    for (auto& b : bodies)
        if (!b.ghost && !b.grabbed) b.trail.push(b.position);
}

void World::setTrailCap(std::size_t cap) {
    config.trailCap = cap;
    for (auto& b : bodies) b.trail.setCap(cap);
}

void World::mergeOverlaps() {
    bool changed = true;
    while (changed) {
        changed = false;
        for (std::size_t i = 0; i < bodies.size() && !changed; ++i) {
            if (bodies[i].ghost || bodies[i].grabbed) continue;
            for (std::size_t j = i + 1; j < bodies.size(); ++j) {
                if (bodies[j].ghost || bodies[j].grabbed) continue;
                Body& A = bodies[i];
                Body& B = bodies[j];
                if (glm::length(B.position - A.position) >= A.radius() + B.radius())
                    continue;
                const bool aHeavier = A.mass >= B.mass;
                Body& heavy = aHeavier ? A : B;
                Body& light = aHeavier ? B : A;
                const double m1 = heavy.mass, m2 = light.mass, m = m1 + m2;
                heavy.velocity = (m1 * heavy.velocity + m2 * light.velocity) / m;
                heavy.position = (m1 * heavy.position + m2 * light.position) / m;
                heavy.density  = (m1 * heavy.density  + m2 * light.density)  / m;
                heavy.mass = m;
                const std::size_t eraseIdx = aHeavier ? j : i;
                bodies.erase(bodies.begin() + std::ptrdiff_t(eraseIdx));
                changed = true;
                break;
            }
        }
    }
}

} // namespace gs
