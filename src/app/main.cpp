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
#include "physics/experiment.hpp"
#include "physics/orbital_elements.hpp"
#include "physics/replay.hpp"
#include "ui/gl_state.hpp"
#include "ui/ui.hpp"

#include <algorithm>
#include <filesystem>

namespace fs = std::filesystem;

namespace {

struct App {
    gs::World world;
    gs::render::Camera cam;
    gs::app::Input input;
    gs::app::EventQueue events;
    gs::Diagnostics diag;
    gs::ExperimentRunner experiments{world, diag};
    gs::ReplayRecorder recorder;
    gs::ReplayPlayer player{world};
    gs::ReplayModeGuard recordGuard;
    gs::ReplayModeGuard replayGuard;
    bool replayActive = false;
    fs::path replayBase = gs::core::Paths::dataDir() / "replay_run";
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

    gs::DiagnosticConfig diagCfg;
    diagCfg.maxHistory = 2000;
    app.diag.begin(app.world, 0, diagCfg);
    std::uint64_t epoch = 0;
    std::uint64_t lastAppEpoch = 0;
    std::uint64_t lastInputEpoch = app.input.sceneEpoch();
    double lastSimTime = app.world.simTime;
    double sampleAccum = 0.0;

    app.input.setCommandSink([&](const gs::ReplayCommand& cmd) {
        if (app.recorder.isRecording()) app.recorder.onCommand(cmd);
    });
    app.world.stepObserver = [&](const gs::World&) {
        if (app.experiments.active() && !app.replayActive) {
            app.diag.sample(app.world, app.input.selectedId());
            app.experiments.onStep();
        }
    };

    auto togglePlay = [&]() {
        if (app.replayActive) {
            if (app.player.isPlaying()) app.player.pause();
            else app.player.play();
        } else {
            app.world.paused = !app.world.paused;
        }
    };
    auto singleStep = [&]() {
        if (app.replayActive) {
            app.player.applyDueCommands();
            app.player.step();
        } else {
            app.world.paused = true;
            app.world.stepOnce();
        }
    };
    auto exitReplay = [&]() {
        if (!app.replayActive) return;
        app.replayActive = false;
        app.replayGuard.exit(app.world);
    };
    auto stopRecording = [&]() {
        app.recorder.stop();
        app.recordGuard.exit(app.world);
        GS_LOG_INFO("recording stopped");
    };
    auto loadExperiment = [&](gs::ExperimentId id) {
        if (app.recorder.isRecording())
            app.recorder.onCommand({app.world.tick, gs::CommandKind::LoadExperiment,
                                    0, 0.0, 0.0, 0.0, std::uint32_t(id)});
        exitReplay();
        app.world.setFixedStepMode(false);
        app.experiments.load(gs::makeExperiment(id));
        app.input.adoptScene(app.experiments.definition().title, app.experiments.refRadiusUnits());
        ++epoch;
        GS_LOG_INFO("experiment loaded: " << app.experiments.definition().title);
    };
    auto exportExperimentCsv = [&]() {
        if (!app.experiments.active()) return false;
        const fs::path path = gs::core::Paths::dataDir() / "experiment_results.csv";
        if (!app.experiments.writeCsv(path)) {
            GS_LOG_ERROR("experiment CSV export failed: " << path.string());
            return false;
        }
        GS_LOG_INFO("experiment CSV written to " << path.string());
        return true;
    };
    auto startRecording = [&]() {
        exitReplay();
        if (app.recorder.isRecording()) return false;
        try {
            app.recordGuard.enter(app.world);
            const gs::Scene initial = gs::snapshotFromWorld(
                app.world, app.input.sceneName(), app.input.sceneGrid(),
                app.input.refRadiusUnits());
            app.recorder.begin(app.world, initial, app.replayBase);
            GS_LOG_INFO("recording started at " << app.replayBase.string());
            return true;
        } catch (const std::exception& e) {
            app.recordGuard.exit(app.world);
            GS_LOG_ERROR("recording failed: " << e.what());
            return false;
        }
    };
    auto startReplay = [&]() {
        try {
            if (app.recorder.isRecording()) stopRecording();
            exitReplay();
            app.player.setExperimentSetup([](int id) {
                return gs::makeExperiment(static_cast<gs::ExperimentId>(id)).makeSetup();
            });
            app.replayGuard.enter(app.world);
            app.player.load(app.replayBase);
            app.replayActive = true;
            ++epoch;
            GS_LOG_INFO("replay loaded from " << app.replayBase.string());
            return true;
        } catch (const std::exception& e) {
            app.replayGuard.exit(app.world);
            GS_LOG_ERROR("replay load failed: " << e.what());
            return false;
        }
    };
    auto replayJump = [&](std::uint64_t tick) {
        if (!app.replayActive) return false;
        const auto prior = app.diag.history;
        app.player.jumpToCheckpoint(tick);
        app.diag.begin(app.world, app.input.selectedId(), diagCfg);
        app.diag.history = prior;
        app.diag.rebaseHistory(app.world, app.input.selectedId(),
                               app.player.currentCheckpointSimTime());
        ++epoch;
        lastInputEpoch = app.input.sceneEpoch();
        lastAppEpoch = epoch;
        lastSimTime = app.world.simTime;
        return true;
    };
    auto applyAuditOptions = [&](double frac, double floor, double dt) {
        app.experiments.setAuditOptions(frac, floor, dt);
        ++epoch;
    };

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

        if (app.replayActive) {
            if (app.player.isPlaying() && !app.player.atEnd())
                app.player.advanceFixed(fd * app.world.timeScale);
            if (app.player.atEnd()) app.player.pause();
        } else {
            app.world.advance(fd);
            if (app.recorder.isRecording()) app.recorder.onTick(app.world);
        }

        if (!app.replayActive) exitReplay();
        if (app.input.sceneEpoch() != lastInputEpoch || app.world.simTime < lastSimTime ||
            epoch != lastAppEpoch) {
            app.diag.begin(app.world, app.input.selectedId(), diagCfg);
            lastInputEpoch = app.input.sceneEpoch();
            lastAppEpoch = epoch;
            lastSimTime = app.world.simTime;
        }
        // The step observer samples diagnostics for every experiment tick; other runs
        // sample on a wall-clock cadence.
        if (!app.experiments.active() || app.replayActive) {
            sampleAccum += fd;
            if (sampleAccum >= 0.08) {
                sampleAccum = 0.0;
                app.diag.sample(app.world, app.input.selectedId());
            }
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

        gs::ui::UiContext uiCtx{&app.world, &app.input, &app.cam, &app.diag,
                                &app.experiments, &app.recorder, &app.player,
                                app.replayActive, float(1.0 / std::max(fd, 1e-3))};
        uiCtx.togglePlay = togglePlay;
        uiCtx.singleStep = singleStep;
        uiCtx.loadExperiment = loadExperiment;
        uiCtx.exportExperimentCsv = exportExperimentCsv;
        uiCtx.startRecording = startRecording;
        uiCtx.stopRecording = stopRecording;
        uiCtx.startReplay = startReplay;
        uiCtx.replayTogglePlay = togglePlay;
        uiCtx.replayStep = singleStep;
        uiCtx.replayJump = replayJump;
        uiCtx.applyAuditOptions = applyAuditOptions;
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
