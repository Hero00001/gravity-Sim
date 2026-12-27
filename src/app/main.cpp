#include <GL/glew.h>
#include <GLFW/glfw3.h>
#include "app/event_queue.hpp"
#include "app/glfw_seam.hpp"
#include "app/input.hpp"
#include "core/logger.hpp"
#include "core/paths.hpp"
#include "render/renderer.hpp"
#include "render/camera.hpp"
#include "render/grid.hpp"
#include "physics/constants.hpp"
#include "physics/diagnostics.hpp"
#include "physics/orbital_elements.hpp"
#include "ui/gl_state.hpp"
#include "ui/ui.hpp"

#include <algorithm>

namespace {

struct App {
    gs::World world;
    gs::render::Camera cam;
    gs::app::Input input;
    gs::app::EventQueue events;
};
App* g_app = nullptr;

void keyCb(GLFWwindow*, int key, int, int action, int mods) {
    if (g_app) g_app->events.pushKey(key, action, mods);
}
void mouseBtnCb(GLFWwindow*, int button, int action, int) {
    if (g_app) g_app->events.pushMouseButton(button, action);
}
void cursorCb(GLFWwindow*, double x, double y) {
    if (g_app) g_app->events.pushCursor(x, y);
}
void scrollCb(GLFWwindow*, double x, double y) {
    if (g_app) g_app->events.pushScroll(x, y);
}
void focusCb(GLFWwindow*, int focused) {
    if (g_app) g_app->events.pushFocus(focused == GLFW_TRUE);
}
void charCb(GLFWwindow*, unsigned int c) {
    if (g_app) g_app->events.pushChar(c);
}

const gs::Body* findBody(const gs::World& w, std::uint64_t id) {
    for (const auto& b : w.bodies)
        if (b.id == id) return &b;
    return nullptr;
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
    glfwWindowHint(GLFW_SAMPLES, 4);
    GLFWwindow* win = glfwCreateWindow(1280, 800, "سديم — Newtonian Gravity Lab", nullptr, nullptr);
    if (!win) {
        GS_LOG_ERROR("glfwCreateWindow failed");
        glfwTerminate();
        return 1;
    }
    glfwMakeContextCurrent(win);
    glfwSwapInterval(1);
    glewExperimental = GL_TRUE;
    if (glewInit() != GLEW_OK) {
        GS_LOG_ERROR("glewInit failed");
        glfwDestroyWindow(win);
        glfwTerminate();
        return 1;
    }
    glClearColor(0.043f, 0.055f, 0.090f, 1.0f);
    glEnable(GL_MULTISAMPLE);
    glEnable(GL_DEPTH_TEST);
    glEnable(GL_BLEND);
    glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);

    App app;
    g_app = &app;
    app.input.bind(&app.world, &app.cam);
    app.input.loadPreset(1);

    glfwSetWindowUserPointer(win, &app);
    glfwSetKeyCallback(win, keyCb);
    glfwSetMouseButtonCallback(win, mouseBtnCb);
    glfwSetCursorPosCallback(win, cursorCb);
    glfwSetScrollCallback(win, scrollCb);
    glfwSetWindowFocusCallback(win, focusCb);
    glfwSetCharCallback(win, charCb);
    // Keep the cursor visible for screen-space picking; looking around is a held right-drag.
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

    gs::ui::SadimUi ui;
    if (!ui.init(win)) {
        GS_LOG_ERROR("ui.init failed");
        ui.shutdown();
        renderer.shutdown();
        g_app = nullptr;
        glfwDestroyWindow(win);
        glfwTerminate();
        return 1;
    }
    GS_LOG_INFO("renderer and instrument UI initialized");

    gs::Diagnostics diag;
    gs::DiagnosticConfig diagCfg;
    diagCfg.maxHistory = 2000;
    diag.begin(app.world, 0, diagCfg);
    double lastSimTime = app.world.simTime;
    std::uint64_t lastSceneEpoch = app.input.sceneEpoch();
    double sampleAccum = 0.0;

    double last = glfwGetTime();
    while (!glfwWindowShouldClose(win)) {
        const double now = glfwGetTime();
        const double fd = now - last;
        last = now;

        int fbw = 1280, fbh = 800;
        glfwGetFramebufferSize(win, &fbw, &fbh);

        // Feed buffered GLFW events to ImGui first so NewFrame() processes this frame's
        // input and computes capture flags. Only non-captured events then reach the canvas.
        ui.feedImGuiEvents(win, app.events.pending());
        ui.beginFrame();
        app.events.dispatch(app.input, ui.wantsMouse(), ui.wantsKeyboard());

        gs::app::InputContext ctx{&app.world, &app.cam, fd, fbw, fbh, !ui.wantsKeyboard()};
        app.input.update(backend, ctx);
        if (app.input.quitRequested) glfwSetWindowShouldClose(win, GLFW_TRUE);

        app.world.advance(fd);

        if (app.input.sceneEpoch() != lastSceneEpoch || app.world.simTime < lastSimTime) {
            diag.begin(app.world, app.input.selectedId(), diagCfg);
            lastSceneEpoch = app.input.sceneEpoch();
        }
        lastSimTime = app.world.simTime;
        sampleAccum += fd;
        if (sampleAccum >= 0.08) {
            sampleAccum = 0.0;
            diag.sample(app.world, app.input.selectedId());
        }

        gs::render::ConicOverlay conic;
        gs::render::ConicOverlay* conicPtr = nullptr;
        if (app.input.isPlacing()) {
            if (const gs::Body* ghost = findBody(app.world, app.input.placingId())) {
                gs::OrbitalAnalyzer analyzer;
                const auto pred = analyzer.predict(app.world, *ghost);
                if (pred.valid) {
                    conic.points = pred.points;
                    // predict() returns primary-relative positions; anchor them on the primary.
                    const auto pid = analyzer.dominantAttractor(app.world, ghost->id);
                    if (const gs::Body* primary = findBody(app.world, pid))
                        conic.origin = primary->position;
                    conicPtr = &conic;
                }
            }
        }

        {
            gs::ui::GlStateGuard guard;
            renderer.draw(app.world, app.cam, fbw, fbh, app.input.gridConfig(),
                          app.input.selectedId(), app.input.hoverId(), conicPtr);
        }

        gs::ui::UiContext uiCtx{&app.world, &app.input, &app.cam, &diag, float(1.0 / std::max(fd, 1e-3))};
        ui.draw(uiCtx);
        {
            gs::ui::GlStateGuard guard;
            ui.endFrame();
        }

        glfwSwapBuffers(win);
        glfwPollEvents();
    }

    GS_LOG_INFO("sadim shutting down normally");
    ui.shutdown();
    renderer.shutdown();
    g_app = nullptr;
    glfwDestroyWindow(win);
    glfwTerminate();
    return 0;
}
