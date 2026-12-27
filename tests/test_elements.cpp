#include "physics/orbital_elements.hpp"
#include "physics/constants.hpp"
#include <algorithm>
#include <cmath>
#include <cstdio>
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
using gs::OrbitalAnalyzer;
using gs::OrbitalElements;

constexpr double kPi = 3.14159265358979323846;

// Sun + test body on a prograde orbit in the x-z plane (+y is the polar axis).
static World makeKeplerWorld(double r, double vScale = 1.0, double inclDeg = 0.0,
                             double nodeDeg = 0.0) {
    World w;
    const double M = 1.989e30;
    const double m = 1.0e20;
    const double mu = gs::G * (M + m);
    Body sun; sun.mass = M; sun.density = 1408.0;
    sun.position = {0, 0, 0}; sun.velocity = {0, 0, 0};
    Body p; p.mass = m; p.density = 3344.0;
    p.position = {r, 0, 0}; p.velocity = {0, 0, -std::sqrt(mu / r) * vScale};
    if (inclDeg != 0.0 || nodeDeg != 0.0) {
        const double inc = inclDeg * kPi / 180.0;
        const double node = nodeDeg * kPi / 180.0;
        const glm::dvec3 r0 = p.position;
        const glm::dvec3 v0 = p.velocity;
        // Rotations about x (inclination) and +y (longitude of ascending node).
        auto rotX = [inc](const glm::dvec3& a) {
            return glm::dvec3(a.x, a.y * std::cos(inc) - a.z * std::sin(inc),
                                   a.y * std::sin(inc) + a.z * std::cos(inc));
        };
        auto rotY = [node](const glm::dvec3& a) {
            return glm::dvec3(a.x * std::cos(node) + a.z * std::sin(node),
                              a.y,
                             -a.x * std::sin(node) + a.z * std::cos(node));
        };
        p.position = rotY(rotX(r0));
        p.velocity = rotY(rotX(v0));
    }
    w.spawn(sun);
    w.spawn(p);
    return w;
}

static void test_circular_and_elliptical_elements() {
    const double r = 2.0e11;
    World w = makeKeplerWorld(r);
    OrbitalAnalyzer a;
    const OrbitalElements el = a.compute(w, w.bodies[1].id);
    CHECK(el.valid);
    CHECK(!el.weakTwoBody);
    CHECK(el.primaryId == w.bodies[0].id);
    CHECK_NEAR(el.a, r, 1e-6 * r);
    CHECK_NEAR(el.e, 0.0, 1e-9);
    CHECK_NEAR(el.T, 2.0 * kPi *
                     std::sqrt(std::pow(r, 3) / (gs::G * (w.bodies[0].mass + w.bodies[1].mass))),
               1e-6 * el.T);
    CHECK_NEAR(el.i, 0.0, 1e-9);
    CHECK_NEAR(el.Omega, 0.0, 1e-9);
    CHECK_NEAR(el.perturbationRatio, 0.0, 1e-30);

    World ew = makeKeplerWorld(r, 1.2);   // elliptical, periapsis at r
    const OrbitalElements ee = a.compute(ew, ew.bodies[1].id);
    CHECK(ee.valid);
    CHECK(ee.e > 0.0 && ee.e < 1.0);
    CHECK(ee.a > r);
    CHECK_NEAR(ee.e, 1.2 * 1.2 - 1.0, 1e-9);   // at periapsis, e = v_p^2 r_p / mu - 1
}

static void test_inclination_and_node() {
    World w = makeKeplerWorld(2.0e11, 1.0, 30.0, 45.0);
    OrbitalAnalyzer a;
    const OrbitalElements el = a.compute(w, w.bodies[1].id);
    CHECK(el.valid);
    CHECK_NEAR(el.i, 30.0 * kPi / 180.0, 1e-9);
    CHECK_NEAR(el.Omega, 45.0 * kPi / 180.0, 1e-9);
    CHECK_NEAR(el.e, 0.0, 1e-9);
}

static void test_argument_of_periapsis_at_node() {
    // Periapsis on the ascending node must give omega = 0 for any i and Omega.
    World w = makeKeplerWorld(2.0e11, 1.2, 30.0, 45.0);
    OrbitalAnalyzer a;
    const OrbitalElements el = a.compute(w, w.bodies[1].id);
    CHECK(el.valid);
    CHECK_NEAR(el.i, 30.0 * kPi / 180.0, 1e-9);
    CHECK_NEAR(el.Omega, 45.0 * kPi / 180.0, 1e-9);
    CHECK_NEAR(el.omega, 0.0, 1e-9);
}

static void test_dominant_attractor_switches() {
    World w = makeKeplerWorld(5.0e11);
    Body jupiter; jupiter.mass = 1.898e27; jupiter.density = 1326;
    jupiter.position = {3.0e11, 0, 0};
    jupiter.velocity = {0, 0, -std::sqrt(gs::G * w.bodies[0].mass / 3.0e11)};
    const auto jid = w.spawn(jupiter);
    Body probe; probe.mass = 1e3; probe.density = 1000;
    probe.position = {3.0e11 + 1.0e9, 0, 0};
    probe.velocity = jupiter.velocity;
    const auto pid = w.spawn(probe);

    OrbitalAnalyzer a;
    CHECK(a.dominantAttractor(w, pid) == jid);
    const OrbitalElements el = a.compute(w, pid);
    CHECK(el.primaryId == jid);
    CHECK(el.weakTwoBody);   // third-body perturbation from the Sun exceeds 1%
    CHECK(el.perturbationRatio > 0.01);
}

static void test_unbound_elements() {
    World w = makeKeplerWorld(1.0e11, 1.6);
    OrbitalAnalyzer a;
    const OrbitalElements el = a.compute(w, w.bodies[1].id);
    CHECK(el.valid);
    CHECK(el.e > 1.0);
    CHECK_NEAR(el.a, 0.0, 1e-30);
    CHECK_NEAR(el.T, 0.0, 1e-30);
    CHECK(el.specificEnergy > 0.0);
}

static void test_snaps_and_mass_ratio_guard() {
    World w = makeKeplerWorld(2.0e11);
    OrbitalAnalyzer a;
    const double mu = gs::G * (w.bodies[0].mass + w.bodies[1].mass);
    const double r = 2.0e11;

    Body b = w.bodies[1];
    b.velocity = {1234.0, -567.0, 890.0};
    CHECK(a.snapVelocity(b, w, gs::SnapKind::Circular));
    const double vc = glm::length(b.velocity);
    CHECK_NEAR(vc / std::sqrt(mu / r) - 1.0, 0.0, 1e-6);

    CHECK(a.snapVelocity(b, w, gs::SnapKind::Escape));
    const double ve = glm::length(b.velocity);
    CHECK_NEAR(ve / std::sqrt(2.0 * mu / r) - 1.0, 0.0, 1e-6);
    CHECK_NEAR(ve / vc, std::sqrt(2.0), 1e-6);

    // Mass ratio above 1% must be rejected without mutating velocity.
    Body heavy = b;
    heavy.mass = 0.02 * w.bodies[0].mass;
    const auto before = heavy.velocity;
    CHECK(!a.snapVelocity(heavy, w, gs::SnapKind::Circular));
    CHECK(heavy.velocity == before);
}

static void test_conic_prediction_and_invalid_reason() {
    const double r = 2.0e11;   // Sun radius ~7e8 m, so eps/r ~ 3.5e-4 and no overlap
    World w = makeKeplerWorld(r);
    OrbitalAnalyzer a;
    const Body primary = w.bodies[0];
    Body ghost = w.bodies[1];
    ghost.id = 999;   // not yet in the world, as during placement

    const auto pred = a.predict(w, ghost);
    CHECK(pred.valid);
    CHECK(pred.points.size() > 200);
    CHECK_NEAR(pred.vCirc / std::sqrt(gs::G * (primary.mass + ghost.mass) / r) - 1.0,
               0.0, 1e-9);
    CHECK_NEAR(pred.vEscape / pred.vCirc, std::sqrt(2.0), 1e-9);
    CHECK(glm::length(pred.points.front() - glm::dvec3(r, 0, 0)) < 1e-6);

    // Integrate the real World with the same step size as the preview; the
    // Plummer-softened two-body path must match the softened preview.
    const double T = 2.0 * kPi *
                     std::sqrt(std::pow(r, 3) / (gs::G * (primary.mass + ghost.mass)));
    CHECK(pred.points.size() > 1);
    const double dt = T / double(pred.points.size() - 1);
    World sim;
    sim.spawn(primary);
    sim.spawn(ghost);
    double worst = 0.0;
    for (std::size_t i = 1; i < pred.points.size(); ++i) {
        sim.step(dt);
        const glm::dvec3 rel = sim.bodies[1].position - sim.bodies[0].position;
        worst = std::max(worst, glm::length(rel - pred.points[i]) / r);
    }
    CHECK(worst < 1e-5);

    Body heavy = ghost;
    heavy.mass = 0.02 * primary.mass;
    const auto bad = a.predict(w, heavy);
    CHECK(!bad.valid);
    CHECK(bad.invalidReason == "two-body prediction not valid for this mass ratio");
}

static void test_conic_moving_primary_and_overlap() {
    const double r = 2.0e11;
    World w = makeKeplerWorld(r);
    const double vDrift = 1.0e4;
    w.bodies[0].velocity = {0, 0, -vDrift};
    w.bodies[1].velocity.z -= vDrift;
    OrbitalAnalyzer a;
    const Body primary = w.bodies[0];
    Body ghost = w.bodies[1];
    ghost.id = 999;
    const auto pred = a.predict(w, ghost);
    CHECK(pred.valid);
    CHECK(pred.points.size() > 200);
    const double T = 2.0 * kPi *
        std::sqrt(std::pow(r, 3) / (gs::G * (primary.mass + ghost.mass)));
    const double dt = T / double(pred.points.size() - 1);
    World sim;
    sim.spawn(primary);
    sim.spawn(ghost);
    double worst = 0.0;
    for (std::size_t i = 1; i < pred.points.size(); ++i) {
        sim.step(dt);
        const glm::dvec3 rel = sim.bodies[1].position - sim.bodies[0].position;
        worst = std::max(worst, glm::length(rel - pred.points[i]) / r);
    }
    CHECK(worst < 1e-5);

    Body overlapping = ghost;
    overlapping.position = primary.position;
    const auto bad = a.predict(w, overlapping, primary.id);
    CHECK(!bad.valid);
    CHECK(bad.invalidReason == "no dominant attractor");
    overlapping.position = primary.position + glm::dvec3(1.0e6, 0, 0);
    const auto inside = a.predict(w, overlapping, primary.id);
    CHECK(!inside.valid);
    CHECK(inside.invalidReason == "ghost overlaps primary");
}

int main() {
    test_circular_and_elliptical_elements();
    test_inclination_and_node();
    test_argument_of_periapsis_at_node();
    test_dominant_attractor_switches();
    test_unbound_elements();
    test_snaps_and_mass_ratio_guard();
    test_conic_prediction_and_invalid_reason();
    test_conic_moving_primary_and_overlap();
    std::printf("all orbital element tests passed (%d assertions)\n", g_checks);
    return g_failures ? 1 : 0;
}
