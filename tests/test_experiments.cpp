#include "physics/experiment.hpp"
#include "physics/diagnostics.hpp"
#include "physics/constants.hpp"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <sstream>
#include <string>

namespace fs = std::filesystem;

static int g_failures = 0;
static int g_checks = 0;
#define CHECK(cond) do { \
    ++g_checks; \
    if (!(cond)) { std::printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond); ++g_failures; } \
} while (0)
#define CHECK_NEAR(a, b, tol) do { \
    ++g_checks; \
    double _a = (a), _b = (b); \
    if (std::fabs(_a - _b) > (tol)) { \
        std::printf("FAIL %s:%d: %s=%.9g vs %s=%.9g\n", __FILE__, __LINE__, #a, _a, #b, _b); \
        ++g_failures; \
    } \
} while (0)

using gs::Diagnostics;
using gs::ExperimentRunner;
using gs::World;

static void test_kepler_fit() {
    World w;
    Diagnostics diag;
    ExperimentRunner runner(w, diag);
    runner.load(gs::makeKeplerThirdLaw());

    CHECK(w.bodies.size() == 5);
    CHECK(w.config.softeningFrac == 0.1);
    CHECK(w.timeScale == 1e5);
    CHECK(!w.paused);
    CHECK(diag.history.size() == 1);
    CHECK(!runner.definition().instructions.empty());
    CHECK(!runner.definition().analyticRelation.empty());
    CHECK(runner.definition().columns.size() >= 4);

    for (int i = 0; i < 110000; ++i) {
        w.step(2000.0);
        diag.sample(w, 0);
        runner.onStep();
    }
    const auto r = runner.result();
    CHECK(r.passed);
    CHECK(r.measured.count("slope") == 1);
    CHECK(r.measured.count("r2") == 1);
    CHECK(r.expected.count("slope") == 1);
    CHECK(r.measured.at("completed_periods") == 4.0);
    CHECK_NEAR(r.measured.at("slope"), r.expected.at("slope"), 0.01 * r.expected.at("slope"));
    CHECK(r.measured.at("r2") > 0.999);
    CHECK(std::isfinite(r.measured.at("intercept")));
    CHECK(!r.verdict.empty());
    CHECK(runner.chartData().size() >= 1);

    const fs::path csv = fs::temp_directory_path() / "sadim_kepler_results.csv";
    CHECK(runner.writeCsv(csv));
    std::ifstream in(csv);
    std::string text((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
    CHECK(text.find("# experiment ") != std::string::npos);
    CHECK(text.find("# analytic_relation ") != std::string::npos);
    CHECK(text.find("# solver direct\n") != std::string::npos);
    CHECK(text.find("# theta 0.5\n") != std::string::npos);
    CHECK(text.find("# column_names ") != std::string::npos);
    int dataRows = 0;
    std::istringstream lines(text);
    std::string line;
    while (std::getline(lines, line)) {
        if (line.empty() || line[0] == '#' || line[0] == 'b') continue;
        ++dataRows;
        int cols = 0;
        std::istringstream row(line);
        std::string field;
        while (std::getline(row, field, ',')) {
            const double v = std::stod(field);
            CHECK(std::isfinite(v));
            ++cols;
        }
        CHECK(cols == int(runner.definition().columns.size()));
    }
    CHECK(dataRows == 4);
    std::error_code rmEc; fs::remove(csv, rmEc);
}

static void test_slingshot() {
    World w;
    Diagnostics diag;
    ExperimentRunner runner(w, diag);
    runner.load(gs::makeSlingshotDeltaV());

    CHECK(w.bodies.size() == 3);
    CHECK(!runner.definition().instructions.empty());
    CHECK(!runner.definition().analyticRelation.empty());
    CHECK(runner.definition().columns.size() >= 4);

    for (int i = 0; i < 100000; ++i) {
        w.step(100.0);
        diag.sample(w, 0);
        runner.onStep();
    }
    const auto r = runner.result();
    CHECK(r.passed);
    CHECK(r.measured.count("delta_v_ms") == 1);
    CHECK(r.measured.count("deflection_rad") == 1);
    CHECK(r.measured.count("heliocentric_speed_before_ms") == 1);
    CHECK(r.measured.count("heliocentric_speed_after_ms") == 1);
    CHECK(r.expected.count("deflection_rad") == 1);
    CHECK(r.measured.at("delta_v_ms") > 0.0);
    CHECK(r.measured.at("deflection_rad") > 0.0);
    CHECK(r.expected.at("deflection_rad") > 0.0);
    CHECK_NEAR(r.measured.at("deflection_rad"), r.expected.at("deflection_rad"),
               0.25 * r.expected.at("deflection_rad"));
    CHECK(std::isfinite(r.measured.at("heliocentric_speed_before_ms")));
    CHECK(std::isfinite(r.measured.at("heliocentric_speed_after_ms")));
    CHECK(r.verdict.find("softening") != std::string::npos);
    CHECK(runner.chartData().size() >= 1);

    const fs::path csv = fs::temp_directory_path() / "sadim_slingshot_results.csv";
    CHECK(runner.writeCsv(csv));
    std::ifstream in(csv);
    std::string text((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
    CHECK(text.find("# measured deflection_rad ") != std::string::npos);
    CHECK(text.find("# expected deflection_rad ") != std::string::npos);
    std::error_code rmEc; fs::remove(csv, rmEc);
}

static void test_conservation_audit() {
    {
        World w;
        Diagnostics diag;
        ExperimentRunner runner(w, diag);
        runner.load(gs::makeConservationAudit());
        CHECK(w.bodies.size() == 2);
        CHECK(runner.auditDt() == World::SIM_DT);
        for (int i = 0; i < 10000; ++i) {
            w.step(World::SIM_DT);
            diag.sample(w, 0);
            runner.onStep();
        }
        const auto r = runner.result();
        CHECK(r.passed);
        CHECK(r.measured.at("dE_rel_max") <= 1e-6);
        CHECK(r.measured.at("steps") == 10000.0);
        CHECK(r.expected.at("dE_rel_max") == 1e-6);
        CHECK(std::isfinite(r.measured.at("dL_rel_max")));
        CHECK(!r.verdict.empty());
    }
    {
        World w;
        Diagnostics diag;
        ExperimentRunner runner(w, diag);
        runner.load(gs::makeConservationAudit());
        runner.setAuditOptions(0.1, 5e4, 10.0);
        CHECK_NEAR(w.config.softeningFrac, 0.1, 1e-12);
        CHECK_NEAR(w.config.softeningFloor, 5e4, 1e-9);
        CHECK_NEAR(w.timeScale, 10.0 / World::SIM_DT, 1e-9);
        for (int i = 0; i < 10000; ++i) {
            w.step(10.0);
            diag.sample(w, 0);
            runner.onStep();
        }
        const auto r = runner.result();
        CHECK(r.passed);
        CHECK(r.measured.at("dE_rel_max") <= 1e-3);
        CHECK(r.measured.at("steps") == 10000.0);
        CHECK(r.expected.at("dE_rel_max") == 1e-3);
        CHECK(runner.chartData().size() >= 2);
    }
}

static void test_load_setup_resets_state() {
    World w;
    Diagnostics diag;
    ExperimentRunner runner(w, diag);
    runner.load(gs::makeKeplerThirdLaw());
    for (int i = 0; i < 200; ++i) {
        w.step(500.0);
        diag.sample(w, 0);
        runner.onStep();
    }
    w.paused = true;
    gs::Body extra; extra.mass = 1e22;
    w.spawn(extra);
    CHECK(w.bodies.size() == 6);
    CHECK(!diag.history.empty());

    runner.load(gs::makeSlingshotDeltaV());
    CHECK(w.bodies.size() == 3);
    CHECK(w.simTime == 0.0);
    CHECK(w.tick == 0);
    CHECK(!w.paused);
    CHECK(diag.history.size() == 1);
    CHECK(runner.result().measured.empty());
    CHECK(runner.chartData().empty());
    CHECK(runner.definition().id == gs::ExperimentId::SlingshotDeltaV);
}

int main() {
    test_kepler_fit();
    test_slingshot();
    test_conservation_audit();
    test_load_setup_resets_state();
    if (g_failures) { std::printf("%d failure(s) out of %d assertions\n", g_failures, g_checks); return 1; }
    std::printf("all experiment tests passed (%d assertions)\n", g_checks);
    return 0;
}
