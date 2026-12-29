#pragma once

#include "app/glfw_seam.hpp"
#include "physics/world.hpp"
#include "physics/scene.hpp"
#include "physics/orbital_elements.hpp"
#include "physics/replay.hpp"
#include "render/camera.hpp"
#include "render/grid.hpp"
#include <GLFW/glfw3.h>
#include <cstdint>
#include <cstddef>
#include <functional>
#include <string>
#include <glm/glm.hpp>

namespace gs::app {

// Per-frame context handed to Input::update().
struct InputContext {
    gs::World* world = nullptr;
    gs::render::Camera* cam = nullptr;
    double frameDelta = 0.0;    // raw wall seconds this frame
    int fbw = 800, fbh = 600;
    bool allowCameraKeys = true; // false while a UI text field wants keyboard input
};

// Owns the input state machine: Idle <-> Placing, plus selection / follow / grab,
// and scene-level state (current grid config, name, reset snapshot). All world
// mutation flows through here.
class Input {
public:
    void onKey(int key, int action, int mods);
    void onMouseButton(int button, int action);
    void onCursor(double x, double y);
    void onScroll(double yoffset);
    void update(IGlfwBackend& backend, InputContext& ctx);   // polled every frame
    bool quitRequested = false;

    // Single reset seam for scene entry and focus recovery.
    void resetInteraction();
    void onFocusLost();
    void onFocusGained();
    void reconcileHeldButtons(IGlfwBackend& backend);

    std::uint64_t selectedId() const { return selectedId_; }
    std::uint64_t hoverId() const { return hoverId_; }
    bool hudVisible() const { return hudVisible_; }
    void setPanelsVisible(bool v) { hudVisible_ = v; }
    bool helpVisible() const { return helpVisible_; }
    std::uint64_t sceneEpoch() const { return sceneEpoch_; }
    bool isFollowing() const { return followId_ != 0; }
    int trailCap() const { return int(kTrailCaps[trailCapIdx_]); }
    bool isPlacing() const { return mode_ == Mode::Placing; }
    std::uint64_t placingId() const { return placingId_; }
    bool isGrabbing() const { return grabbing_; }
    bool hasPendingPress() const { return pendingPress_; }
    bool isLooking() const { return lookHeld_; }

    // Scene-level accessors. main.cpp and the UI read and adjust these each frame.
    void bind(gs::World* w, gs::render::Camera* c) { world_ = w; cam_ = c; }
    void loadPreset(int n);                             // 1..4
    bool quicksave();                                   // F5
    bool quickload();                                   // F9
    std::uint64_t saveAttemptId() const { return saveAttemptId_; }
    bool lastSaveOk() const { return lastSaveOk_; }
    void resetToSnapshot();                             // F10
    void setGridMode(gs::render::GridMode m) { gridCfg_.mode = m; }
    void adoptScene(const std::string& name, double refRadiusUnits,
                    double framingRadiusUnits = 0.0);   // 0 = frame the reference radius
    void setCommandSink(std::function<void(const gs::ReplayCommand&)> sink) {
        commandSink_ = std::move(sink);
    }
    bool snapVelocity(gs::SnapKind kind);
    const gs::render::GridConfig& gridConfig() const { return gridCfg_; }
    gs::SceneGrid sceneGrid() const { return toSceneGrid(gridCfg_); }
    double refRadiusUnits() const { return refRadiusUnits_; }
    const std::string& sceneName() const { return sceneName_; }

private:
    enum class Mode { Idle, Placing };
    Mode mode_ = Mode::Idle;
    std::uint64_t placingId_ = 0;
    bool rmbHeld_ = false;
    bool lookHeld_ = false;                             // RMB/MMB drag = look around
    bool focused_ = true;
    bool needsReconcile_ = false;
    float lastX_ = 400.f, lastY_ = 300.f;
    bool firstMouse_ = true;
    int trailCapIdx_ = 4;                               // 1024
    bool hudVisible_ = false;                           // drawers and dock hidden on first launch
    bool helpVisible_ = false;                          // F1 key reference
    gs::World* world_ = nullptr;
    gs::render::Camera* cam_ = nullptr;
    int fbw_ = 800, fbh_ = 600;
    static constexpr std::size_t kTrailCaps[6] = {64, 128, 256, 512, 1024, 2048};

    // selection / follow / grab
    std::uint64_t selectedId_ = 0;
    std::uint64_t hoverId_ = 0;
    std::uint64_t followId_ = 0;
    bool grabbing_ = false;
    std::uint64_t grabbedId_ = 0;
    bool pendingPress_ = false;
    std::uint64_t pressBodyId_ = 0;
    float pressX_ = 0, pressY_ = 0;
    glm::vec3 grabPlaneCenter_{0, 0, 0};               // fixed plane through body at grab start
    glm::vec3 grabPrevUnits_{0, 0, 0};
    glm::vec3 grabVelUnits_{0, 0, 0};                  // units/sec, smoothed

    // scene-level state
    gs::render::GridConfig gridCfg_;                   // current grid, mirrored for the renderer
    std::string sceneName_ = "Sandbox";
    std::uint64_t sceneEpoch_ = 0;
    std::uint64_t saveAttemptId_ = 0;
    bool lastSaveOk_ = true;
    gs::Scene snapshot_;                               // reset snapshot (taken at preset load / quickload)
    double refRadiusUnits_ = 5000.0;                  // camera framing reference

    void startPlacing();
    void finishPlacing(bool cancel);
    std::uint64_t pickBody(float px, float py);
    glm::vec3 grabPlanePointUnits(float px, float py);
    void dropGhostBodies();
    void emitCommand(gs::CommandKind kind, std::uint64_t bodyId = 0,
                     double p1 = 0.0, double p2 = 0.0, double p3 = 0.0,
                     std::uint32_t flags = 0, std::uint64_t tickOverride = 0,
                     std::string sceneSnapshot = {}) const;

    std::function<void(const gs::ReplayCommand&)> commandSink_;
    static gs::render::GridConfig toGridConfig(const gs::SceneGrid& g);
    static gs::SceneGrid toSceneGrid(const gs::render::GridConfig& c);
    std::string quicksavePath() const;
};

} // namespace gs::app
