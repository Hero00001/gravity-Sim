#pragma once

#include "ui/theme.hpp"
#include "ui/fonts.hpp"
#include "ui/plots.hpp"
#include "app/event_queue.hpp"
#include "physics/experiment.hpp"
#include "physics/replay.hpp"
#include <filesystem>
#include <functional>
#include <string>
#include <vector>

struct GLFWwindow;

namespace gs {
class World;
class Diagnostics;
class ExperimentRunner;
class ReplayRecorder;
class ReplayPlayer;
}

namespace gs::render {
struct Camera;
}

namespace gs::app {
class Input;
}

namespace gs::ui {

enum class UiMode { Explore, Lab, Validate };

struct UiContext {
    gs::World* world = nullptr;
    gs::app::Input* input = nullptr;
    gs::render::Camera* cam = nullptr;
    gs::Diagnostics* diag = nullptr;
    gs::ExperimentRunner* experiments = nullptr;
    gs::ReplayRecorder* recorder = nullptr;
    gs::ReplayPlayer* player = nullptr;
    bool replayActive = false;
    float fps = 0.0f;
    std::function<void()> togglePlay;
    std::function<void()> singleStep;
    std::function<void(gs::ExperimentId)> loadExperiment;
    std::function<bool()> exportExperimentCsv;
    std::function<bool()> startRecording;
    std::function<void()> stopRecording;
    std::function<bool()> startReplay;
    std::function<void()> replayTogglePlay;
    std::function<void()> replayStep;
    std::function<bool(std::uint64_t)> replayJump;
    std::function<void(double, double, double)> applyAuditOptions;
};

// Instrument-panel UI drawn with Dear ImGui and ImPlot over the shared 3D canvas.
// Tabs switch modes without reloading the world; panels never own simulation state.
class SadimUi {
public:
    bool init(GLFWwindow* win);
    void shutdown();

    void feedImGuiEvents(GLFWwindow* win, const std::vector<gs::app::EventQueue::Event>& events);
    void beginFrame();
    void endFrame();
    bool wantsMouse() const;
    bool wantsKeyboard() const;

    void draw(UiContext& ctx);
    void pushToast(const std::string& message, bool error = false);

    const ObservatoryTheme& theme() const { return theme_; }

private:
    struct Toast {
        std::string text;
        bool error = false;
        double expiresAt = 0.0;
    };

    ObservatoryTheme theme_;
    FontAtlas fonts_;
    DiagnosticsPlots plots_;
    UiMode mode_ = UiMode::Explore;
    bool ribbonOpen_ = true;
    std::string iniPath_;
    double clock_ = 0.0;
    std::vector<Toast> toasts_;
    std::uint64_t lastSaveCounter_ = 0;
    int checkpointIdx_ = 0;

    void setMode(UiMode mode, gs::app::Input& input);
    void loadPrefs();
    void savePrefs() const;
    void drawTopBar(UiContext& ctx);
    void drawLeftDrawer(UiContext& ctx);
    void drawRightDrawer(UiContext& ctx);
    void drawBottomDock(UiContext& ctx);
    void drawExperimentPanel(UiContext& ctx);
    void drawReplayPanel(UiContext& ctx);
    void drawRibbon(UiContext& ctx);
    void drawKeyReference(UiContext& ctx);
    void drawToasts();
};

} // namespace gs::ui
