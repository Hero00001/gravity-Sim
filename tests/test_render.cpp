#include "render/mesh.hpp"
#include "render/grid.hpp"
#include "render/camera.hpp"
#include "render/visual_size.hpp"
#include "physics/body.hpp"
#include "physics/constants.hpp"
#include <cmath>
#include <cstdio>
#include <vector>
#include <algorithm>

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

// --- mesh: exact bounds, no extra ring past the south pole ---
static void test_sphere_mesh_bounds() {
    const int stacks = 16, sectors = 24;
    const double r = 3.5;
    const auto v = gs::render::sphereVertices(r, stacks, sectors);

    CHECK(v.size() == std::size_t(stacks) * sectors * 6 * 3);   // exact count, no extra ring
    for (float x : v) CHECK(x >= -float(r) - 1e-5f && x <= float(r) + 1e-5f);

    float minY = 1e30f, maxY = -1e30f;
    for (std::size_t i = 1; i < v.size(); i += 3) {
        minY = std::min(minY, v[i]);
        maxY = std::max(maxY, v[i]);
    }
    CHECK(minY <= -float(r) + 1e-4f && minY >= -float(r) - 1e-4f);
    CHECK(maxY <= float(r) + 1e-4f && maxY >= float(r) - 1e-4f);
}

// --- grid: immutable base, pure displacement, no rest-level drift ---
static void test_grid_base_stable_and_pure() {
    gs::render::GridConfig cfg;                       // size 20000, div 25, y=-600
    const auto base = gs::render::buildGridBase(cfg);
    CHECK(!base.empty());
    CHECK(base.size() % 6 == 0);                      // line segments: pairs of xyz
    for (std::size_t i = 0; i < base.size(); i += 3)
        CHECK_NEAR(base[i + 1], float(cfg.planeYFactor * cfg.sizeUnits), 1e-3f);
    for (int i = 0; i < 100; ++i) {
        const auto again = gs::render::buildGridBase(cfg);
        CHECK(again == base);                          // deterministic, never mutated
    }
}

static void test_grid_bodyless_displacement_identity() {
    gs::render::GridConfig cfg;
    const auto base = gs::render::buildGridBase(cfg);
    std::vector<gs::Body> none;
    for (int i = 0; i < 100; ++i) {
        const auto out = gs::render::displaceGrid(base, cfg, none);
        CHECK(out == base);                            // rest level never drifts
    }
}

static void test_grid_flat_mode_identity_and_bend_dips_down() {
    gs::render::GridConfig cfg;
    cfg.mode = gs::render::GridMode::Flat;
    const auto base = gs::render::buildGridBase(cfg);
    gs::Body heavy; heavy.mass = 1.989e30; heavy.density = 1408.0;
    heavy.position = {0, 0, 0};
    CHECK(gs::render::displaceGrid(base, cfg, {heavy}) == base);

    cfg.mode = gs::render::GridMode::Bend;
    const auto bent = gs::render::displaceGrid(base, cfg, {heavy});
    CHECK(bent.size() == base.size());
    double maxDip = 0.0;
    for (std::size_t i = 0; i < bent.size(); i += 3) {
        const double dy = double(base[i + 1]) - double(bent[i + 1]);
        CHECK(dy >= -1e-6);                            // never displaced upward
        maxDip = std::max(maxDip, dy);
    }
    CHECK(maxDip > 0.0);
    CHECK(maxDip <= 0.25 * cfg.sizeUnits + 1e-6);      // clamp respected
}

static void test_camera_pick_math() {
    gs::render::Camera cam;
    cam.pos = glm::vec3(0.0f, 0.0f, 5000.0f);
    cam.yaw = -90.0f; cam.pitch = 0.0f;                 // looks down -Z toward the origin
    const float aspect = 1.0f;
    const glm::vec3 target(0.0f, 0.0f, 0.0f);
    const glm::vec3 ndc = cam.projectToNDC(target, aspect);
    CHECK(std::fabs(ndc.x) < 1e-3f);
    CHECK(std::fabs(ndc.y) < 1e-3f);
    CHECK(ndc.z > -1.0f && ndc.z < 1.0f);
    const glm::vec3 dir = cam.unprojectDir(ndc.x, ndc.y, aspect);
    const glm::vec3 hit = gs::render::Camera::rayPlaneIntersect(cam.pos, dir, target, cam.front());
    CHECK(std::fabs(hit.x - target.x) < 1e-2f);
    CHECK(std::fabs(hit.y - target.y) < 1e-2f);
    CHECK(std::fabs(hit.z - target.z) < 1e-2f);
}

static void test_grid_bend_is_visible_and_localized() {
    // The signature "spacetime sheet" must actually be visible: a real Sun's Schwarzschild
    // radius makes the physical dip ~1e-8 of the grid, i.e. a dead-flat sheet. The bend
    // therefore uses a scene-relative well whose depth still tracks mass. It must be a
    // meaningful fraction of the grid AND localized around the mass (not a global tilt).
    gs::render::GridConfig cfg;                       // size 20000, div 25
    const auto base = gs::render::buildGridBase(cfg);
    gs::Body heavy; heavy.mass = 1.989e30; heavy.density = 1408.0;
    heavy.position = {0, 0, 0};
    const auto bent = gs::render::displaceGrid(base, cfg, {heavy});
    CHECK(bent.size() == base.size());

    double maxDip = 0.0, nearDip = 0.0, farDip = 1e30;
    for (std::size_t i = 0; i < bent.size(); i += 3) {
        const double x = base[i], z = base[i + 2];
        const double r = std::sqrt(x * x + z * z);
        const double dip = double(base[i + 1]) - double(bent[i + 1]);
        maxDip = std::max(maxDip, dip);
        if (r < 0.10 * cfg.sizeUnits) nearDip = std::max(nearDip, dip);
        if (r > 0.45 * cfg.sizeUnits) farDip = std::min(farDip, dip);
    }
    CHECK(maxDip > 0.05 * cfg.sizeUnits);              // clearly visible, not a flat sheet
    CHECK(maxDip <= 0.25 * cfg.sizeUnits + 1e-6);      // clamp respected
    CHECK(nearDip > farDip);                           // a well, not a global tilt

    // Within a scene, the heavier body must carve the deeper well (the sheet keeps the
    // mass ordering; the absolute depth is normalized to the scene's heaviest body).
    gs::Body heavy2 = heavy; heavy2.position = {-5000, 0, 0};
    gs::Body light  = heavy; light.mass = 1.989e27; light.position = {5000, 0, 0};
    const auto bent2 = gs::render::displaceGrid(base, cfg, {heavy2, light});
    double dipAtHeavy = 0.0, dipAtLight = 0.0, dHeavy = 1e30, dLight = 1e30;
    for (std::size_t i = 0; i < bent2.size(); i += 3) {
        const double x = base[i], z = base[i + 2];
        const double dip = double(base[i + 1]) - double(bent2[i + 1]);
        const double rh = std::hypot(x - heavy2.position.x, z - heavy2.position.z);
        const double rl = std::hypot(x - light.position.x, z - light.position.z);
        if (rh < dHeavy) { dHeavy = rh; dipAtHeavy = dip; }
        if (rl < dLight) { dLight = rl; dipAtLight = dip; }
    }
    CHECK(dipAtHeavy > dipAtLight);
}

static void test_projected_radius_math() {
    using namespace gs::render;
    // Known distances: the Sun's honest display disc (~589 units with the pair-gap
    // floor) at the Solar System's framed camera distance on a 1080p, 45-degree
    // viewport projects to well under a pixel, so it correctly takes the dot path.
    const double sunFullView = projectedRadiusPixels(1.0e6, 589.0, 1080.0, 45.0);
    CHECK_NEAR(sunFullView, 0.768, 0.002);
    CHECK(sunFullView < kDotThresholdPx);
    // A 2000-unit disc at the same distance is already past the threshold.
    CHECK(projectedRadiusPixels(1.0e6, 2000.0, 1080.0, 45.0) >= kDotThresholdPx);
    // Halving the view distance doubles the projected radius (pure perspective).
    CHECK_NEAR(projectedRadiusPixels(5.0e5, 589.0, 1080.0, 45.0), 2.0 * sunFullView, 1e-9);
    // Linear in display radius and in viewport height.
    CHECK_NEAR(projectedRadiusPixels(1.0e6, 1178.0, 1080.0, 45.0), 2.0 * sunFullView, 1e-9);
    CHECK_NEAR(projectedRadiusPixels(1.0e6, 589.0, 2160.0, 45.0), 2.0 * sunFullView, 1e-9);
    // The inverse recovers the input radius exactly.
    CHECK_NEAR(worldUnitsForPixelRadius(sunFullView, 1.0e6, 1080.0, 45.0), 589.0, 1e-6);
    // The dot/sphere threshold flips exactly where the projected radius crosses it.
    const double flipUnits = worldUnitsForPixelRadius(kDotThresholdPx, 1.0e6, 1080.0, 45.0);
    CHECK(projectedRadiusPixels(1.0e6, flipUnits * 0.999, 1080.0, 45.0) < kDotThresholdPx);
    CHECK(projectedRadiusPixels(1.0e6, flipUnits * 1.001, 1080.0, 45.0) >= kDotThresholdPx);
}

int main() {
    test_camera_pick_math();
    test_sphere_mesh_bounds();
    test_grid_base_stable_and_pure();
    test_grid_bodyless_displacement_identity();
    test_grid_flat_mode_identity_and_bend_dips_down();
    test_grid_bend_is_visible_and_localized();
    test_projected_radius_math();
    if (g_failures) { std::printf("%d failure(s) out of %d assertions\n", g_failures, g_checks); return 1; }
    std::printf("all render tests passed (%d assertions)\n", g_checks);
    return 0;
}
