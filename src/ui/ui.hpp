#pragma once

#include "ui/theme.hpp"
#include "ui/fonts.hpp"
#include "ui/plots.hpp"
#include "app/event_queue.hpp"
#include <filesystem>
#include <string>
#include <vector>

struct GLFWwindow;

namespace gs {
class World;
class Diagnostics;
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
    float fps = 0.0f;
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

    void setMode(UiMode mode, gs::app::Input& input);
    void loadPrefs();
    void savePrefs() const;
    void drawTopBar(UiContext& ctx);
    void drawLeftDrawer(UiContext& ctx);
    void drawRightDrawer(UiContext& ctx);
    void drawBottomDock(UiContext& ctx);
    void drawRibbon(UiContext& ctx);
    void drawKeyReference(UiContext& ctx);
    void drawToasts();
};

} // namespace gs::ui
