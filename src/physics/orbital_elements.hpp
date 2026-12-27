#pragma once
#include "physics/world.hpp"
#include <cstdint>
#include <string>
#include <vector>

namespace gs {

// Osculating two-body elements of one body relative to a dominant attractor.
// Angles are in radians; `a`, `T` are 0 for unbound orbits.
// `weakTwoBody` warns that the two-body approximation is not trustworthy here.
struct OrbitalElements {
    bool   valid = false;
    double a = 0.0;
    double e = 0.0;
    double i = 0.0;
    double Omega = 0.0;
    double omega = 0.0;
    double T = 0.0;
    double specificEnergy = 0.0;
    double specificAngularMomentum = 0.0;
    double mu = 0.0;
    double perturbationRatio = 0.0;
    bool   weakTwoBody = false;
    std::uint64_t primaryId = 0;
};

// Preview of a ghost body's path in the dominant attractor's frame, integrating
// the same Plummer-softened relative acceleration the World uses.
struct ConicPrediction {
    bool   valid = false;
    std::string invalidReason;
    std::vector<glm::dvec3> points;   // relative positions (m), primary at origin
    double vCirc = 0.0;
    double vEscape = 0.0;
    double a = 0.0;
    double e = 0.0;
};

enum class SnapKind { Circular, Escape };

class OrbitalAnalyzer {
public:
    std::uint64_t dominantAttractor(const World& w, std::uint64_t bodyId) const;
    OrbitalElements compute(const World& w, std::uint64_t bodyId,
                            std::uint64_t primaryId = 0) const;
    ConicPrediction predict(const World& w, const Body& ghost,
                            std::uint64_t primaryId = 0) const;
    bool snapVelocity(Body& b, const World& w, SnapKind kind,
                      std::uint64_t primaryId = 0) const;

    static double circularSpeed(double mu, double r);
    static double escapeSpeed(double mu, double r);
};

} // namespace gs
