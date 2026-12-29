#include "app/glfw_seam.hpp"
#include "app/input.hpp"
#include "core/logger.hpp"
#include "core/paths.hpp"
#include "physics/constants.hpp"
#include "render/camera.hpp"
#include <GLFW/glfw3.h>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <string>
#include <utility>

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

namespace {
constexpr int kFbw = 1280;
constexpr int kFbh = 800;

struct Fixture {
    gs::World world;
    gs::render::Camera cam;
    gs::app::Input input;
    gs::app::FakeGlfwBackend backend;
    gs::app::InputContext ctx{&world, &cam, 1.0 / 60.0, kFbw, kFbh};

    Fixture() { input.bind(&world, &cam); }

    std::pair<float, float> screenOf(const gs::Body& b) const {
        const float aspect = float(kFbw) / float(kFbh);
        const glm::vec3 ndc = cam.projectToNDC(
            glm::vec3(b.position) / float(gs::UNIT), aspect);
        return {(ndc.x * 0.5f + 0.5f) * float(kFbw),
                (1.0f - (ndc.y * 0.5f + 0.5f)) * float(kFbh)};
    }

    void moveTo(float x, float y) { input.onCursor(double(x), double(y)); }

    void startPlacingAtCorner() {
        moveTo(8.f, 8.f);
        input.onMouseButton(GLFW_MOUSE_BUTTON_LEFT, GLFW_PRESS);
    }

    void load(int n) {
        input.loadPreset(n);
        input.update(backend, ctx);        // establish fbw_/fbh_ for screen-space picking
    }

    void startGrabOn(int bodyIndex) {
        const auto [px, py] = screenOf(world.bodies[std::size_t(bodyIndex)]);
        moveTo(px, py);
        input.onMouseButton(GLFW_MOUSE_BUTTON_LEFT, GLFW_PRESS);
        moveTo(px + 24.f, py);
    }

    bool anyGhost() const {
        for (const auto& b : world.bodies) if (b.ghost) return true;
        return false;
    }
    bool anyGrabbed() const {
        for (const auto& b : world.bodies) if (b.grabbed) return true;
        return false;
    }
};

void test_mode_reset_on_scene_entry() {
    const fs::path base = fs::temp_directory_path() / "sadim_input_test";
    std::error_code ec;
    fs::create_directories(base, ec);
    gs::core::Paths::setBaseDirectory(base);
    CHECK(gs::core::Logger::instance().open(gs::core::Paths::logFile()));
    CHECK(gs::core::Logger::instance().isOpen());

    Fixture f;
    f.load(1);
    f.startPlacingAtCorner();
    CHECK(f.input.isPlacing());
    CHECK(f.input.placingId() != 0);
    CHECK(f.anyGhost());

    // preset key while placing must leave left-click working immediately.
    f.load(2);
    CHECK(!f.input.isPlacing());
    CHECK(f.input.placingId() == 0);
    CHECK(!f.anyGhost());
    CHECK(f.world.bodies.size() == 3);
    f.startPlacingAtCorner();
    CHECK(f.input.isPlacing());                 // click works without Esc
    f.input.onMouseButton(GLFW_MOUSE_BUTTON_LEFT, GLFW_RELEASE);
    CHECK(!f.input.isPlacing());

    // F10 reset to snapshot while placing.
    f.load(3);
    f.startPlacingAtCorner();
    CHECK(f.input.isPlacing());
    f.input.resetToSnapshot();
    CHECK(!f.input.isPlacing());
    CHECK(f.input.placingId() == 0);
    CHECK(!f.anyGhost());

    // F9 quickload while placing: save a real file through Paths::dataDir() first.
    const fs::path quick = gs::core::Paths::dataDir() / "quicksave.gsim";
    ec.clear();
    fs::create_directories(quick.parent_path(), ec);
    CHECK(gs::saveScene(gs::preset(4), quick.string()));
    f.startPlacingAtCorner();
    CHECK(f.input.isPlacing());
    CHECK(f.input.quickload());
    CHECK(!f.input.isPlacing());
    CHECK(f.input.placingId() == 0);
    CHECK(!f.anyGhost());
    CHECK(f.world.bodies.size() == 40);

    // F5 / F9 key bindings reach the same quicksave / quickload paths and reset modes.
    ec.clear();
    fs::remove(quick, ec);
    CHECK(!fs::exists(quick));
    f.input.onKey(GLFW_KEY_F5, GLFW_PRESS, 0);
    CHECK(fs::is_regular_file(quick));
    f.startPlacingAtCorner();
    CHECK(f.input.isPlacing());
    f.input.onKey(GLFW_KEY_F9, GLFW_PRESS, 0);
    CHECK(!f.input.isPlacing());
    CHECK(!f.anyGhost());

    // Failed quicksave/quickload must be reported via bool return + Logger, not ignored.
    CHECK(f.input.quicksave());
    CHECK(fs::is_regular_file(quick));
    {
        std::ofstream bad(quick, std::ios::binary | std::ios::trunc);
        bad << "gsim 2\nthis is not a scene\n";
    }
    CHECK(!f.input.quickload());
    // Also exercise the F9 key path on a corrupt file (must not throw or change bodies).
    const std::size_t bodiesBeforeBadLoad = f.world.bodies.size();
    f.input.onKey(GLFW_KEY_F9, GLFW_PRESS, 0);
    CHECK(f.world.bodies.size() == bodiesBeforeBadLoad);
    const std::string logText = [&] {
        std::ifstream in(gs::core::Paths::logFile(), std::ios::binary);
        std::string all, one;
        while (std::getline(in, one)) all += one + "\n";
        return all;
    }();
    CHECK(logText.find("[ERROR]") != std::string::npos);
    CHECK(logText.find("quickload failed") != std::string::npos);
    CHECK(logText.find("line ") != std::string::npos);   // parse error carries a line number

    ec.clear();
    fs::remove_all(base, ec);
    gs::core::Paths::resetBaseDirectory();
}

void test_focus_loss_recovery() {
    Fixture f;
    f.load(2);
    f.startGrabOn(0);
    CHECK(f.input.isGrabbing());
    CHECK(f.anyGrabbed());
    f.input.onMouseButton(GLFW_MOUSE_BUTTON_RIGHT, GLFW_PRESS);  // ignored while grabbing
    CHECK(!f.input.isLooking());

    // Alt-tab / defocus: grab, look, pending press and mode all clear.
    f.input.onFocusLost();
    CHECK(!f.input.isGrabbing());
    CHECK(!f.anyGrabbed());
    CHECK(!f.input.isLooking());
    CHECK(!f.input.hasPendingPress());
    CHECK(!f.input.isPlacing());
    CHECK(f.input.placingId() == 0);
    CHECK(!f.input.isFollowing());

    // Cursor motion after focus loss must not move bodies or rotate the camera.
    const float yaw = f.cam.yaw, pitch = f.cam.pitch;
    const auto pos0 = f.world.bodies[0].position;
    f.moveTo(500.f, 300.f);
    CHECK_NEAR(f.cam.yaw, yaw, 0.0);
    CHECK_NEAR(f.cam.pitch, pitch, 0.0);
    CHECK(f.world.bodies[0].position == pos0);

    // Focus loss while placing drops the ghost body too.
    f.startPlacingAtCorner();
    CHECK(f.anyGhost());
    f.input.onFocusLost();
    CHECK(!f.anyGhost());
    CHECK(!f.input.isPlacing());

    // Focus regained with the mouse button released outside the window: the next
    // update reconciles held state against the real backend.
    f.input.onMouseButton(GLFW_MOUSE_BUTTON_RIGHT, GLFW_PRESS);
    CHECK(f.input.isLooking());
    f.input.onFocusLost();
    f.input.onFocusGained();
    f.backend.setMouseButton(GLFW_MOUSE_BUTTON_RIGHT, GLFW_RELEASE);
    f.input.update(f.backend, f.ctx);
    CHECK(!f.input.isLooking());
}

void test_update_while_unfocused_clears_held_state() {
    Fixture f;
    f.load(2);
    f.input.onMouseButton(GLFW_MOUSE_BUTTON_RIGHT, GLFW_PRESS);
    CHECK(f.input.isLooking());
    f.backend.setMouseButton(GLFW_MOUSE_BUTTON_RIGHT, GLFW_PRESS);
    f.input.onFocusLost();
    // A frame delivered while the window is not focused must not re-arm look or press.
    f.input.update(f.backend, f.ctx);
    CHECK(!f.input.isLooking());
    CHECK(!f.input.hasPendingPress());
}

void test_rmb_look_ignored_while_grabbing() {
    Fixture f;
    f.load(2);
    f.startGrabOn(0);
    CHECK(f.input.isGrabbing());
    const float yaw0 = f.cam.yaw, pitch0 = f.cam.pitch;
    f.input.onMouseButton(GLFW_MOUSE_BUTTON_RIGHT, GLFW_PRESS);
    f.moveTo(700.f, 260.f);
    CHECK_NEAR(f.cam.yaw, yaw0, 0.0);
    CHECK_NEAR(f.cam.pitch, pitch0, 0.0);

    // Releasing the grab and then pressing RMB allows normal look again.
    f.input.onMouseButton(GLFW_MOUSE_BUTTON_LEFT, GLFW_RELEASE);
    CHECK(!f.input.isGrabbing());
    CHECK(!f.input.isLooking());
    f.input.onMouseButton(GLFW_MOUSE_BUTTON_RIGHT, GLFW_PRESS);
    CHECK(f.input.isLooking());
    f.moveTo(740.f, 260.f);
    CHECK(std::fabs(f.cam.yaw - yaw0) > 0.1f);
    f.input.onMouseButton(GLFW_MOUSE_BUTTON_RIGHT, GLFW_RELEASE);
    CHECK(!f.input.isLooking());
}

void test_deterministic_camera_movement() {
    Fixture f;
    f.load(1);
    const glm::vec3 pos0 = f.cam.pos;
    const float dt = 0.1f;
    f.ctx.frameDelta = dt;
    const float speed = std::max(5000.0f, 0.5f * glm::length(pos0)) * dt;

    f.backend.setKey(GLFW_KEY_W, GLFW_PRESS);
    f.input.update(f.backend, f.ctx);
    const glm::vec3 expected = pos0 + speed * f.cam.front();
    CHECK_NEAR(f.cam.pos.x, expected.x, 1e-3f * speed);
    CHECK_NEAR(f.cam.pos.y, expected.y, 1e-3f * speed);
    CHECK_NEAR(f.cam.pos.z, expected.z, 1e-3f * speed);

    const glm::vec3 pos1 = f.cam.pos;
    f.backend.setKey(GLFW_KEY_W, GLFW_RELEASE);
    f.input.update(f.backend, f.ctx);
    CHECK(f.cam.pos == pos1);
}
void test_reset_clears_selection() {
    Fixture f;
    f.load(2);
    const auto [px, py] = f.screenOf(f.world.bodies[0]);
    f.moveTo(px, py);
    f.input.onMouseButton(GLFW_MOUSE_BUTTON_LEFT, GLFW_PRESS);
    f.input.onMouseButton(GLFW_MOUSE_BUTTON_LEFT, GLFW_RELEASE);
    CHECK(f.input.selectedId() == f.world.bodies[0].id);
    f.input.resetInteraction();
    CHECK(f.input.selectedId() == 0);

    f.moveTo(px + 2.f, py);
    f.input.onMouseButton(GLFW_MOUSE_BUTTON_LEFT, GLFW_PRESS);
    f.input.onMouseButton(GLFW_MOUSE_BUTTON_LEFT, GLFW_RELEASE);
    CHECK(f.input.selectedId() == f.world.bodies[0].id);
    f.input.onFocusLost();
    CHECK(f.input.selectedId() == 0);
}
} // namespace

void test_scene_reset_keeps_tick_monotonic() {
    Fixture f;
    f.load(1);
    for (int i = 0; i < 40; ++i) f.world.step(gs::World::SIM_DT);
    CHECK(f.world.tick == 40);

    f.input.loadPreset(2);
    CHECK(f.world.tick == 40);

    for (int i = 0; i < 5; ++i) f.world.step(gs::World::SIM_DT);
    CHECK(f.world.tick == 45);
    f.input.resetToSnapshot();
    CHECK(f.world.tick == 45);
}

int main() {
    test_mode_reset_on_scene_entry();
    test_focus_loss_recovery();
    test_update_while_unfocused_clears_held_state();
    test_rmb_look_ignored_while_grabbing();
    test_deterministic_camera_movement();
    test_reset_clears_selection();
    test_scene_reset_keeps_tick_monotonic();
    if (g_failures) { std::printf("%d failure(s) out of %d assertions\n", g_failures, g_checks); return 1; }
    std::printf("all input tests passed (%d assertions)\n", g_checks);
    return 0;
}
