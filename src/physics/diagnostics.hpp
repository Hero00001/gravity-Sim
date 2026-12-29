#pragma once
#include "physics/world.hpp"
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <string>
#include <vector>

namespace gs {

// One row of the diagnostic timeline. Every field is SI: s, J, kg m^2/s, m, m/s.
// `sep` and `speed` are measured relative to the dominant attractor of `selectedId`.
struct DiagnosticSample {
    double t = 0.0;
    double E = 0.0;
    double L = 0.0;
    double dE_rel = 0.0;
    double dL_rel = 0.0;
    double sep = 0.0;
    double speed = 0.0;
    double a = 0.0;
    double e = 0.0;
    double T = 0.0;
    bool   auditValid = true;   // false when the baseline is ill-conditioned or a body is grabbed
};

struct CsvMetadata {
    double G = 6.67430e-11;
    double dt = World::SIM_DT;
    double softeningFrac = 0.1;
    double softeningFloor = 5.0e4;
    std::string solver = "direct";   // "direct" or "barnes-hut"
    double theta = 0.5;
    std::string scenario = "Sandbox";
};

struct DiagnosticConfig {
    std::size_t maxHistory = 0;   // 0 = keep every sample
};

// Total energy of the non-ghost bodies using Plummer-consistent potential energy:
//   E = sum_i (1/2) m_i |v_i|^2 - sum_{i<j} G m_i m_j / sqrt(r_ij^2 + eps_ij^2)
// with eps_ij = pairSoftening(b_i, b_j, cfg). For the direct solver a_i = -grad_{r_i} U
// exactly, so drift in E measures integrator error instead of a softening offset;
// above 64 bodies Barnes-Hut approximates distant groups using the same pair formula.
double totalEnergy(const World& w);
glm::dvec3 totalAngularMomentumVector(const World& w);

class Diagnostics {
public:
    std::vector<DiagnosticSample> history;

    void begin(const World& w, std::uint64_t selectedId, DiagnosticConfig cfg = {});
    void sample(const World& w, std::uint64_t selectedId, std::uint64_t dominantId = 0);
    void reset();

    double totalEnergy(const World& w) const { return gs::totalEnergy(w); }
    double totalAngularMomentum(const World& w) const;   // magnitude of totalAngularMomentumVector
    double maxAbsDRel() const;
    double maxAbsLRel() const;
    bool   auditValid() const { return auditValid_; }
    DiagnosticConfig config() const { return cfg_; }

    // Keeps samples up to `upToTime`, rebases their relative drift on the world's
    // current baseline, and appends the current state as the latest sample.
    void rebaseHistory(const World& w, std::uint64_t selectedId, double upToTime);

    static std::string csvHeader(const CsvMetadata& meta);
    bool writeCsv(const std::filesystem::path& file, const CsvMetadata& meta) const;

private:
    double E0_ = 0.0;
    double L0_ = 0.0;
    bool   auditValid_ = true;
    DiagnosticConfig cfg_;
};

} // namespace gs
