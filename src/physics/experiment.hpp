#pragma once

#include "physics/diagnostics.hpp"
#include "physics/orbital_elements.hpp"
#include "physics/scene.hpp"
#include "physics/world.hpp"
#include <cstdint>
#include <filesystem>
#include <functional>
#include <map>
#include <string>
#include <vector>

namespace gs {

enum class ExperimentId { KeplerThirdLaw, SlingshotDeltaV, ConservationAudit };

struct ExperimentColumn {
    std::string key;
    std::string label;
    std::string unit;
};

struct ChartSeries {
    std::string title;
    std::string xLabel;
    std::string yLabel;
    std::vector<double> x;
    std::vector<double> y;
};

struct ExperimentResult {
    std::map<std::string, double> measured;
    std::map<std::string, double> expected;
    std::string verdict;
    bool passed = false;
};

struct ExperimentSample {
    double t = 0.0;
    double x = 0.0;
    double y = 0.0;
    std::uint64_t bodyId = 0;
};

struct ExperimentRow {
    std::uint64_t bodyId = 0;
    std::map<std::string, double> values;
};

// Scratch space shared by an experiment's hooks and the runner.
struct ExperimentContext {
    World* world = nullptr;
    Diagnostics* diag = nullptr;
    OrbitalAnalyzer* analyzer = nullptr;
    double dt = World::SIM_DT;
    double softeningFrac = 0.1;
    double softeningFloor = 5.0e4;
    std::vector<ExperimentSample> samples;
    std::vector<ExperimentRow> rows;
    std::map<std::string, double> measured;
    std::map<std::string, double> expected;
    std::map<std::string, double> state;   // per-body accumulators, encoded by id
    std::string verdict;
    bool passed = false;
    bool completed = false;
};

struct ExperimentDefinition {
    ExperimentId id = ExperimentId::KeplerThirdLaw;
    std::string title;
    std::string instructions;
    std::string analyticRelation;
    std::vector<ExperimentColumn> columns;
    std::function<Scene()> makeSetup;
    std::function<void(ExperimentContext&)> onStep;
    std::function<ExperimentResult(const ExperimentContext&)> evaluate;
    std::string chartTitle;
    std::string chartXLabel;
    std::string chartYLabel;
};

ExperimentDefinition makeKeplerThirdLaw();
ExperimentDefinition makeSlingshotDeltaV();
ExperimentDefinition makeConservationAudit();
ExperimentDefinition makeExperiment(ExperimentId id);

// Owns the active experiment's sample tables, results and CSV export.
class ExperimentRunner {
public:
    ExperimentRunner(World& w, Diagnostics& d) : world_(&w), diag_(&d) {}

    void load(ExperimentDefinition def);
    void onStep();
    ExperimentResult result() const { return result_; }
    const ExperimentDefinition& definition() const { return def_; }
    bool active() const { return hasDef_; }

    // Used by the conservation audit controls in the Lab drawer.
    void setAuditOptions(double softeningFrac, double softeningFloor, double dt);
    double auditDt() const { return ctx_.dt; }
    double softeningFrac() const { return ctx_.softeningFrac; }
    double softeningFloor() const { return ctx_.softeningFloor; }
    double refRadiusUnits() const { return refRadiusUnits_; }

    bool writeCsv(const std::filesystem::path& file) const;
    std::vector<ChartSeries> chartData() const;

private:
    World* world_ = nullptr;
    Diagnostics* diag_ = nullptr;
    OrbitalAnalyzer analyzer_;
    ExperimentDefinition def_;
    ExperimentContext ctx_;
    ExperimentResult result_;
    double refRadiusUnits_ = 5000.0;
    bool hasDef_ = false;
};

} // namespace gs
