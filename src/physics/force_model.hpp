#pragma once

#include "physics/body.hpp"
#include <cstddef>
#include <vector>

namespace gs {

class World;

struct WorldConfig {
    double softeningFrac  = 0.1;
    double softeningFloor = 5.0e4;   // m
    double trailSampleDt  = 0.033;   // wall-seconds between trail samples
    std::size_t trailCap  = 512;     // ring-buffer cap (samples)
    int    maxStepsPerFrame = 8;
    double maxFrameDelta   = 0.25;   // s
};

double pairSoftening(const Body& a, const Body& b, const WorldConfig& cfg);

// Injectable force computation. Kept GL-free so alternate force laws (e.g. 1PN
// corrections) can be added without changing World, diagnostics or the UI.
class IForceModel {
public:
    virtual ~IForceModel() = default;
    virtual std::vector<glm::dvec3> accelerations(const std::vector<Body>& bodies,
                                                   const WorldConfig& cfg) const = 0;
};

// Existing Newtonian direct / Barnes-Hut computation, unchanged.
class NewtonianForceModel final : public IForceModel {
public:
    double theta = 0.5;
    std::vector<glm::dvec3> accelerations(const std::vector<Body>& bodies,
                                          const WorldConfig& cfg) const override;
};

// Injectable time integration.
class IIntegrator {
public:
    virtual ~IIntegrator() = default;
    virtual void step(World& world, double dt) = 0;
};

// Existing leapfrog kick-drift-kick step, unchanged.
class LeapfrogKDK final : public IIntegrator {
public:
    void step(World& world, double dt) override;
};

} // namespace gs
