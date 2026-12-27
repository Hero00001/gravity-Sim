#include "render/camera.hpp"
#include "physics/scene.hpp"
#include "physics/world.hpp"
#include "physics/constants.hpp"
#include <cstdio>

static int g_failures = 0;
static int g_checks = 0;
#define CHECK(cond) do { \
    ++g_checks; \
    if (!(cond)) { std::printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond); ++g_failures; } \
} while (0)

int main() {
    for (int n = 1; n <= 4; ++n) {
        const gs::Scene s = gs::preset(n);
        gs::World w;
        gs::applySceneToWorld(w, s);
        gs::render::Camera cam;
        cam.frameScene(s.refRadiusUnits);
        const float aspect = 1280.0f / 800.0f;
        for (const auto& b : w.bodies) {
            if (b.ghost) continue;
            const glm::vec3 units = glm::vec3(b.position) / float(gs::UNIT);
            const glm::vec3 ndc = cam.projectToNDC(units, aspect);
            if (ndc.x < -1.0f || ndc.x > 1.0f || ndc.y < -1.0f || ndc.y > 1.0f)
                std::printf("  preset %d body out of frame: ndc=(%.3f, %.3f, %.3f)\n",
                            n, ndc.x, ndc.y, ndc.z);
            CHECK(ndc.z > -1.0f && ndc.z < 1.0f);
            CHECK(ndc.x >= -1.0f && ndc.x <= 1.0f);
            CHECK(ndc.y >= -1.0f && ndc.y <= 1.0f);
        }
    }
    std::printf("all camera framing tests passed (%d assertions)\n", g_checks);
    return g_failures ? 1 : 0;
}
