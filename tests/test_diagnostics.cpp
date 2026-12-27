#include "physics/diagnostics.hpp"
#include "physics/constants.hpp"
#include "physics/scene.hpp"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <limits>
#include <random>
#include <sstream>
#include <string>
#include <vector>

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
using gs::Body;
using gs::World;

// Bound two-body setup with a softened circular orbit (period ≈ 1.0e4 s).
static World makeBoundPair() {
    World w;
    const double m1 = 5.9e24, m2 = 1.0e20, r = 1.0e7;
    const double mtot = m1 + m2;
    Body a; a.mass = m1; a.position = {-r * m2 / mtot, 0, 0};
    Body b; b.mass = m2; b.position = { r * m1 / mtot, 0, 0};
    const double eps = std::max(0.1 * (a.radius() + b.radius()), 5.0e4);
    const double vrel = std::sqrt(gs::G * mtot * (r * r) /
                                  std::pow(r * r + eps * eps, 1.5));
    a.velocity = {0, 0, -vrel * m2 / mtot};
    b.velocity = {0, 0,  vrel * m1 / mtot};
    w.spawn(a);
    w.spawn(b);
    return w;
}

static void test_softened_potential_force_consistency() {
    // -grad_{r_i} U must equal the force solver's acceleration, with eps large
    // enough that using plain 1/r^2 would fail this check.
    World w;
    Body a; a.mass = 5.9e24; a.density = 5515; a.position = {0, 0, 0};
    Body b; b.mass = 7.3e22; b.density = 3344; b.position = {2.0e7, 1.0e6, -5.0e5};
    Body c; c.mass = 3.1e21; c.density = 2000; c.position = {-1.5e7, 4.0e6, 2.0e6};
    w.spawn(a); w.spawn(b); w.spawn(c);

    const auto acc = w.computeAccelerations();
    const double h = 1000.0;   // central difference large enough to avoid cancellation at ~2e7 m
    for (std::size_t i = 0; i < w.bodies.size(); ++i) {
        for (int axis = 0; axis < 3; ++axis) {
            const double orig = w.bodies[i].position[axis];
            w.bodies[i].position[axis] = orig + h;
            const double Ep = gs::totalEnergy(w);
            w.bodies[i].position[axis] = orig - h;
            const double Em = gs::totalEnergy(w);
            w.bodies[i].position[axis] = orig;
            const double numerical = -(Ep - Em) / (2.0 * h * w.bodies[i].mass);
            const double expected = acc[i][axis];
            const double scale = std::max(std::abs(expected), 1e-12);
            const double rel = std::abs(numerical - expected) / scale;
            CHECK(rel < 1e-6);
        }
    }
}

static void test_energy_drift_10000_steps_default_dt() {
    World w = makeBoundPair();
    gs::Diagnostics d;
    d.begin(w, w.bodies[1].id);
    for (int i = 1; i <= 10000; ++i) {
        w.step(World::SIM_DT);
        d.sample(w, w.bodies[1].id);
    }
    CHECK(d.history.size() == 10001);
    CHECK(d.auditValid());
    CHECK(d.maxAbsDRel() <= 1e-6);
    CHECK(d.maxAbsLRel() <= 1e-6);
    CHECK(std::isfinite(d.history.back().E));
    CHECK(std::isfinite(d.history.back().L));
}

static void test_energy_drift_10000_steps_dt10() {
    World w = makeBoundPair();
    gs::Diagnostics d;
    d.begin(w, w.bodies[1].id);
    for (int i = 1; i <= 10000; ++i) {
        w.step(10.0);
        d.sample(w, w.bodies[1].id);
    }
    CHECK(d.history.size() == 10001);
    CHECK(d.auditValid());
    CHECK(d.maxAbsDRel() <= 1e-3);
    CHECK(d.maxAbsLRel() <= 1e-3);
    // A coarser step must actually produce measurable drift, not a constant E.
    const World fine = makeBoundPair();
    gs::Diagnostics df;
    df.begin(fine, fine.bodies[1].id);
    World f = fine;
    for (int i = 1; i <= 10000; ++i) {
        f.step(World::SIM_DT);
        df.sample(f, f.bodies[1].id);
    }
    CHECK(d.maxAbsDRel() > df.maxAbsDRel());
}

static void test_audit_flags() {
    World w = makeBoundPair();
    gs::Diagnostics d;
    d.begin(w, w.bodies[1].id);
    CHECK(d.history.size() == 1);
    CHECK(d.history.back().auditValid);

    w.bodies[1].grabbed = true;
    d.sample(w, w.bodies[1].id);
    CHECK(!d.history.back().auditValid);
    w.bodies[1].grabbed = false;

    // Near-zero total energy (unbound pair with cancelling kinetic/potential terms).
    World u;
    Body a; a.mass = 5.9e24; a.position = {-1.0e8, 0, 0}; a.velocity = {0, 0, 0};
    Body b; b.mass = 1.0e10; b.position = { 1.0e8, 0, 0};
    const double eps = gs::pairSoftening(a, b, u.config);
    const double r = 2.0e8;
    b.velocity = {0, 0, std::sqrt(2.0 * gs::G * (a.mass + b.mass) / std::sqrt(r * r + eps * eps))};
    u.spawn(a); u.spawn(b);
    gs::Diagnostics du;
    du.begin(u, b.id);
    CHECK(!du.auditValid());
    CHECK(!du.history.back().auditValid);

    // Ghost bodies must not contribute to E or L; NaN input must invalidate the audit.
    World g = makeBoundPair();
    gs::Diagnostics dg;
    dg.begin(g, g.bodies[1].id);
    const double E0 = dg.history.back().E;
    const double L0 = dg.history.back().L;
    Body ghost; ghost.mass = 1e30; ghost.ghost = true;
    ghost.position = {1e10, 0, 0}; ghost.velocity = {0, 1e6, 0};
    g.spawn(ghost);
    dg.sample(g, g.bodies[1].id);
    CHECK_NEAR(dg.history.back().E, E0, 1e-12 * std::abs(E0));
    CHECK_NEAR(dg.history.back().L, L0, 1e-12 * std::abs(L0));
    CHECK(dg.history.back().auditValid);

    g.bodies[0].position.x = std::numeric_limits<double>::quiet_NaN();
    dg.sample(g, g.bodies[1].id);
    CHECK(!dg.history.back().auditValid);
}

static void test_history_cap() {
    World w = makeBoundPair();
    gs::DiagnosticConfig cfg;
    cfg.maxHistory = 5;
    gs::Diagnostics d;
    d.begin(w, w.bodies[1].id, cfg);
    for (int i = 0; i < 20; ++i) {
        w.step(World::SIM_DT);
        d.sample(w, w.bodies[1].id);
    }
    CHECK(d.history.size() == 5);
}

static void validateCsv(const std::filesystem::path& path, const gs::CsvMetadata& meta,
                        std::size_t expectedRows) {
    std::ifstream in(path, std::ios::binary);
    CHECK(in.good());
    std::string line;
    int metadataLines = 0;
    bool sawHeader = false;
    std::size_t dataRows = 0;
    while (std::getline(in, line)) {
        if (!line.empty() && line.back() == '\r') line.pop_back();
        if (line.rfind("# ", 0) == 0) {
            ++metadataLines;
            if (line.rfind("# G ", 0) == 0)
                CHECK(std::fabs(std::stod(line.substr(4)) - meta.G) < 1e-24);
            else if (line.rfind("# dt ", 0) == 0)
                CHECK(std::fabs(std::stod(line.substr(5)) - meta.dt) < 1e-15);
            else if (line.rfind("# scenario ", 0) == 0)
                CHECK(line.substr(11) == meta.scenario);
            continue;
        }
        if (!sawHeader) {
            CHECK(line == "t_s,E_J,dE_rel,L_kgm2s,dL_rel,sep_m,speed_ms,a_m,e,T_s");
            sawHeader = true;
            continue;
        }
        int fields = 0;
        std::string field;
        std::istringstream row(line);
        while (std::getline(row, field, ',')) {
            ++fields;
            CHECK(!field.empty());
            CHECK(std::isfinite(std::stod(field)));
        }
        CHECK(fields == 10);
        ++dataRows;
    }
    in.close();   // Windows refuses to delete a file while an ifstream holds it
    CHECK(metadataLines == 8);
    CHECK(sawHeader);
    CHECK(dataRows == expectedRows);
    std::filesystem::remove(path);
}

static void test_csv_for_all_presets() {
    const auto base = std::filesystem::temp_directory_path() /
                      ("sadim_diag_csv_" + std::to_string(std::random_device{}()));
    std::filesystem::create_directories(base);
    for (int n = 1; n <= 4; ++n) {
        const gs::Scene s = gs::preset(n);
        CHECK(!s.bodies.empty());
        World w;
        gs::applySceneToWorld(w, s);
        w.timeScale = 1.0;
        gs::Diagnostics d;
        d.begin(w, w.bodies.back().id);
        for (int i = 0; i < 10; ++i) {
            w.advance(1.0 / 60.0);
            d.sample(w, w.bodies.back().id);
        }
        gs::CsvMetadata meta;
        meta.scenario = s.name;
        meta.solver = (w.bodies.size() > 64) ? "barnes-hut" : "direct";
        const auto path = base / ("preset_" + std::to_string(n) + ".csv");
        CHECK(d.writeCsv(path, meta));
        validateCsv(path, meta, d.history.size());
    }

    // P0-10 acceptance: 10,000 steps of a bound two-body run export cleanly.
    World w = makeBoundPair();
    gs::Diagnostics d;
    d.begin(w, w.bodies[1].id);
    for (int i = 0; i < 10000; ++i) {
        w.step(World::SIM_DT);
        d.sample(w, w.bodies[1].id);
    }
    gs::CsvMetadata meta;
    meta.scenario = "Bound two-body 10000 steps";
    const auto path = base / "bound_10000.csv";
    CHECK(d.writeCsv(path, meta));
    validateCsv(path, meta, d.history.size());
    std::filesystem::remove_all(base);
}

int main() {
    test_softened_potential_force_consistency();
    test_energy_drift_10000_steps_default_dt();
    test_energy_drift_10000_steps_dt10();
    test_audit_flags();
    test_history_cap();
    test_csv_for_all_presets();
    std::printf("all diagnostics tests passed (%d assertions)\n", g_checks);
    return g_failures ? 1 : 0;
}
