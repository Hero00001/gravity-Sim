#include "app/event_queue.hpp"
#include "app/input.hpp"
#include "app/glfw_seam.hpp"
#include <GLFW/glfw3.h>
#include <cmath>
#include <cstdio>

static int g_failures = 0;
static int g_checks = 0;
#define CHECK(cond) do { \
    ++g_checks; \
    if (!(cond)) { std::printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond); ++g_failures; } \
} while (0)

static void test_ui_click_does_not_spawn_or_grab() {
    gs::World w;
    gs::render::Camera cam;
    gs::app::Input input;
    input.bind(&w, &cam);
    input.loadPreset(1);
    gs::app::FakeGlfwBackend backend;
    gs::app::InputContext ctx{&w, &cam, 0.016, 1280, 800, false};
    input.update(backend, ctx);

    const std::size_t before = w.bodies.size();
    gs::app::EventQueue q;
    // Click aimed at a UI panel while ImGui wants the mouse.
    q.pushCursor(200.0, 120.0);
    q.pushMouseButton(GLFW_MOUSE_BUTTON_LEFT, GLFW_PRESS);
    q.pushMouseButton(GLFW_MOUSE_BUTTON_LEFT, GLFW_RELEASE);
    q.dispatch(input, true, false);
    input.update(backend, ctx);

    CHECK(w.bodies.size() == before);
    CHECK(!input.isPlacing());
    CHECK(input.selectedId() == 0);
    CHECK(!input.hasPendingPress());
}

static void test_release_delivered_to_canvas_after_drag_over_panel() {
    gs::World w;
    gs::render::Camera cam;
    gs::app::Input input;
    input.bind(&w, &cam);
    input.loadPreset(1);
    gs::app::FakeGlfwBackend backend;
    gs::app::InputContext ctx{&w, &cam, 0.016, 1280, 800, false};
    input.update(backend, ctx);

    const std::size_t before = w.bodies.size();
    gs::app::EventQueue q;
    // Press on canvas begins placement, then cursor moves over a panel for release.
    q.pushCursor(1160.0, 130.0);
    q.pushMouseButton(GLFW_MOUSE_BUTTON_LEFT, GLFW_PRESS);
    q.dispatch(input, false, false);
    CHECK(input.isPlacing());
    const gs::Body* ghost = nullptr;
    for (const auto& b : w.bodies) if (b.ghost) ghost = &b;
    CHECK(ghost != nullptr);
    if (!ghost) return;

    q.pushCursor(80.0, 80.0);
    q.pushScroll(0.0, 3.0);   // scroll over UI should not push the placing body
    q.pushMouseButton(GLFW_MOUSE_BUTTON_LEFT, GLFW_RELEASE);
    q.dispatch(input, true, false);
    CHECK(!input.isPlacing());
    CHECK(w.bodies.size() == before + 1);
    for (const auto& b : w.bodies) CHECK(!b.ghost);
}

static void test_ui_keyboard_capture_and_f1() {
    gs::World w;
    gs::render::Camera cam;
    gs::app::Input input;
    input.bind(&w, &cam);
    input.loadPreset(1);
    gs::app::FakeGlfwBackend backend;
    gs::app::InputContext ctx{&w, &cam, 0.016, 1280, 800, true};
    input.update(backend, ctx);

    gs::app::EventQueue q;
    q.pushKey(GLFW_KEY_P, GLFW_PRESS, 0);      // typing p into a field must not pause
    q.pushKey(GLFW_KEY_Q, GLFW_PRESS, 0);      // or quit
    q.pushKey(GLFW_KEY_F1, GLFW_PRESS, 0);     // F1 still toggles key reference
    q.dispatch(input, true, true);
    CHECK(!w.paused);
    CHECK(!input.quitRequested);
    CHECK(input.helpVisible());
}

static void test_focus_loss_clears_canvas_buttons() {
    gs::World w;
    gs::render::Camera cam;
    gs::app::Input input;
    input.bind(&w, &cam);
    input.loadPreset(1);
    gs::app::FakeGlfwBackend backend;
    gs::app::InputContext ctx{&w, &cam, 0.016, 1280, 800, false};
    input.update(backend, ctx);

    gs::app::EventQueue q;
    q.pushCursor(1160.0, 130.0);
    q.pushMouseButton(GLFW_MOUSE_BUTTON_LEFT, GLFW_PRESS);
    q.dispatch(input, false, false);
    CHECK(input.isPlacing());

    q.pushFocus(false);
    q.pushMouseButton(GLFW_MOUSE_BUTTON_LEFT, GLFW_RELEASE);
    q.dispatch(input, false, false);
    CHECK(!input.isPlacing());
    CHECK(input.selectedId() == 0);
}

static void test_repeated_press_ownership_and_focus_queue_drop() {
    gs::World w;
    gs::render::Camera cam;
    gs::app::Input input;
    input.bind(&w, &cam);
    input.loadPreset(1);
    CHECK(!input.hudVisible());   // first launch shows only canvas, top bar, and ribbon

    gs::app::FakeGlfwBackend backend;
    gs::app::InputContext ctx{&w, &cam, 0.016, 1280, 800, false};
    input.update(backend, ctx);

    // Press on canvas, then a second press/release over a UI panel must not steal ownership.
    gs::app::EventQueue q;
    q.pushCursor(1160.0, 130.0);
    q.pushMouseButton(GLFW_MOUSE_BUTTON_LEFT, GLFW_PRESS);
    q.dispatch(input, false, false);
    CHECK(input.isPlacing());

    q.pushMouseButton(GLFW_MOUSE_BUTTON_LEFT, GLFW_PRESS);   // duplicate press over UI
    q.dispatch(input, true, false);
    q.pushMouseButton(GLFW_MOUSE_BUTTON_LEFT, GLFW_RELEASE);
    q.dispatch(input, true, false);
    CHECK(!input.isPlacing());
    for (const auto& b : w.bodies) CHECK(!b.ghost);

    // Events queued right before focus loss are dropped, and input while unfocused is ignored.
    q.pushCursor(1160.0, 130.0);
    q.pushMouseButton(GLFW_MOUSE_BUTTON_LEFT, GLFW_PRESS);
    q.pushFocus(false);
    q.pushMouseButton(GLFW_MOUSE_BUTTON_LEFT, GLFW_PRESS);
    q.pushKey(GLFW_KEY_P, GLFW_PRESS, 0);
    q.pushMouseButton(12, GLFW_PRESS);   // out-of-range button index is safely ignored
    q.pushMouseButton(12, GLFW_RELEASE);
    q.dispatch(input, false, false);
    CHECK(!input.isPlacing());
    CHECK(!w.paused);
    for (const auto& b : w.bodies) CHECK(!b.ghost);

    // Buttons 0..15 do not overrun internal tracking on press.
    q.pushFocus(true);
    q.dispatch(input, true, false);
    for (int b = 8; b < 16; ++b) {
        q.pushMouseButton(b, GLFW_PRESS);
        q.pushMouseButton(b, GLFW_RELEASE);
    }
    q.dispatch(input, false, false);
}

int main() {
    test_ui_click_does_not_spawn_or_grab();
    test_release_delivered_to_canvas_after_drag_over_panel();
    test_ui_keyboard_capture_and_f1();
    test_focus_loss_clears_canvas_buttons();
    test_repeated_press_ownership_and_focus_queue_drop();
    std::printf("all event queue tests passed (%d assertions)\n", g_checks);
    return g_failures ? 1 : 0;
}
