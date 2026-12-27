#include <GL/glew.h>
#include <GLFW/glfw3.h>
#include "app/glfw_seam.hpp"
#include "app/input.hpp"
#include "core/logger.hpp"
#include "core/paths.hpp"
#include "render/renderer.hpp"
#include "render/mesh.hpp"
#include "render/camera.hpp"
#include "render/grid.hpp"
#include "physics/constants.hpp"
#include "render/hud.hpp"
#include <string>
#include <cmath>

namespace {
// Aggregates the per-run app state so GLFW callbacks can reach it via the global pointer.
struct App {
    gs::World world;
    gs::render::Camera cam;
    gs::app::Input input;
    gs::render::Hud hud;
};
App* g_app = nullptr;

void keyCb(GLFWwindow*, int key, int, int action, int mods) {
    if (g_app) g_app->input.onKey(key, action, mods);
}
void mouseBtnCb(GLFWwindow*, int button, int action, int) {
    if (g_app) g_app->input.onMouseButton(button, action);
}
void cursorCb(GLFWwindow*, double x, double y) {
    if (g_app) g_app->input.onCursor(x, y);
}
void scrollCb(GLFWwindow*, double, double y) {
    if (g_app) g_app->input.onScroll(y);
}
void focusCb(GLFWwindow*, int focused) {
    if (!g_app) return;
    if (focused == GLFW_TRUE) g_app->input.onFocusGained();
    else                      g_app->input.onFocusLost();
}
} // namespace

int main() {
    // Diagnostics must be live before GLFW, GLEW or shader compilation can fail,
    // because the windowed build has no console to fall back on.
    gs::core::Logger& logger = gs::core::Logger::instance();
    logger.open(gs::core::Paths::logFile());
    glfwSetErrorCallback(&gs::core::Logger::glfwErrorSink);
    GS_LOG_INFO("sadim starting; log at '" << logger.filePath().string() << "'");

    if (!glfwInit()) {
        GS_LOG_ERROR("glfwInit failed");
        return 1;
    }
    // 4x MSAA for smooth sphere/grid edges (silently falls back if unsupported).
    glfwWindowHint(GLFW_SAMPLES, 4);
    GLFWwindow* win = glfwCreateWindow(1280, 800, "سديم — Newtonian Gravity Lab", nullptr, nullptr);
    if (!win) {
        GS_LOG_ERROR("glfwCreateWindow failed");
        glfwTerminate();
        return 1;
    }
    glfwMakeContextCurrent(win);
    glfwSwapInterval(1);                       // vsync: stable ~60 fps + no GPU spin
    glewExperimental = GL_TRUE;
    if (glewInit() != GLEW_OK) {
        GS_LOG_ERROR("glewInit failed");
        glfwDestroyWindow(win);
        glfwTerminate();
        return 1;
    }
    glClearColor(0.016f, 0.020f, 0.031f, 1.0f);  // deep space, not pure black
    glEnable(GL_MULTISAMPLE);
    glEnable(GL_DEPTH_TEST);
    glEnable(GL_BLEND);
    glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);

    App app;
    g_app = &app;

    // Start with a preset loaded and wire input to the app state.
    // and load preset 1 (Solar System), which also auto-frames the camera.
    app.input.bind(&app.world, &app.cam);
    app.input.loadPreset(1);

    glfwSetWindowUserPointer(win, &app);
    glfwSetKeyCallback(win, keyCb);
    glfwSetMouseButtonCallback(win, mouseBtnCb);
    glfwSetCursorPosCallback(win, cursorCb);
    glfwSetScrollCallback(win, scrollCb);
    glfwSetWindowFocusCallback(win, focusCb);
    // Visible cursor: screen-space picking (select / grab / place) needs real window
    // coordinates. GLFW_CURSOR_DISABLED reports an *unbounded* virtual position, which
    // made every click miss its target and spawn a body instead. Looking around is now
    // a held RMB (or MMB) drag — see input.cpp.
    glfwSetInputMode(win, GLFW_CURSOR, GLFW_CURSOR_NORMAL);
    gs::app::RealGlfwBackend backend(win);

    gs::render::Renderer renderer;
    if (!renderer.init()) {
        GS_LOG_ERROR("renderer.init failed");
        g_app = nullptr;
        glfwDestroyWindow(win);
        glfwTerminate();
        return 1;
    }
    if (!app.hud.init()) {
        GS_LOG_ERROR("hud.init failed");
        renderer.shutdown();
        g_app = nullptr;
        glfwDestroyWindow(win);
        glfwTerminate();
        return 1;
    }
    GS_LOG_INFO("renderer and HUD initialized");

    double last = glfwGetTime();                          // first-frame guard
    while (!glfwWindowShouldClose(win)) {
        const double now = glfwGetTime();
        const double fd = now - last;
        last = now;

        int fbw, fbh;
        glfwGetFramebufferSize(win, &fbw, &fbh);

        gs::app::InputContext ctx{&app.world, &app.cam, fd, fbw, fbh};
        app.input.update(backend, ctx);
        if (app.input.quitRequested) glfwSetWindowShouldClose(win, GLFW_TRUE);

        app.world.advance(fd);

        gs::render::HudData hd;
        hd.fbw = fbw; hd.fbh = fbh;
        hd.fps = float(1.0 / std::max(fd, 1e-3));
        hd.simTime = app.world.simTime;
        hd.timeScale = app.world.timeScale;
        hd.paused = app.world.paused;
        hd.bodyCount = int(app.world.bodies.size());
        hd.sceneName = app.input.sceneName();
        hd.hudVisible = app.input.hudVisible();
        hd.helpVisible = app.input.helpVisible();
        hd.following = app.input.isFollowing();
        hd.trailCap = app.input.trailCap();
        {
            const auto sid = app.input.selectedId();
            if (sid != 0) {
                for (const auto& b : app.world.bodies) {
                    if (b.id != sid) continue;
                    hd.hasSelection = true; hd.selId = b.id;
                    hd.selMass = b.mass;
                    hd.selSpeed = glm::length(b.velocity) / 1000.0;     // km/s
                    double maxm = -1.0; const gs::Body* heavy = nullptr;
                    for (const auto& o : app.world.bodies)
                        if (!o.ghost && o.mass > maxm) { maxm = o.mass; heavy = &o; }
                    if (heavy && heavy->id != b.id)
                        hd.selDist = glm::length(b.position - heavy->position) / 1000.0;  // km
                    break;
                }
            }
            if (app.input.isPlacing()) {
                hd.placing = true;
                for (const auto& b : app.world.bodies)
                    if (b.id == app.input.placingId()) { hd.placeMass = b.mass; break; }
            }
        }

        renderer.draw(app.world, app.cam, fbw, fbh, app.input.gridConfig(),
                      app.input.selectedId(), app.input.hoverId());
        app.hud.draw(hd);
        glfwSwapBuffers(win);
        glfwPollEvents();
    }
    GS_LOG_INFO("sadim shutting down normally");
    app.hud.shutdown();
    renderer.shutdown();
    g_app = nullptr;
    glfwDestroyWindow(win);
    glfwTerminate();
    return 0;
}
