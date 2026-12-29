#pragma once

#include "physics/scene.hpp"
#include "physics/world.hpp"
#include <algorithm>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <functional>
#include <map>
#include <string>
#include <vector>

namespace gs {

enum class CommandKind : std::uint32_t {
    None = 0,
    PlaceBody,
    CancelPlace,
    SetMass,
    SetVelocity,
    SnapCircular,
    SnapEscape,
    TogglePause,
    SingleStep,
    LoadPreset,
    LoadExperiment,
    RemoveBody,
    SetPosition,
    LoadScene,
    ResetSnapshot
};

struct ReplayCommand {
    std::uint64_t tick = 0;
    CommandKind kind = CommandKind::None;
    std::uint64_t bodyId = 0;
    double p1 = 0.0;
    double p2 = 0.0;
    double p3 = 0.0;
    std::uint32_t flags = 0;
    std::string sceneSnapshot;   // populated for LoadScene / ResetSnapshot
};

struct ReplayCheckpoint {
    std::uint64_t tick = 0;
    double simTime = 0.0;
    std::uint64_t nextId = 0;
    std::vector<std::uint64_t> bodyIds;
    std::string sceneSnapshot;   // complete .gsim v2 scene text
};

// Shared mutation path for live input, UI actions and replay playback.
// idMap translates recorded body ids onto ids assigned in the replay world.
void applyReplayCommand(World& w, const ReplayCommand& cmd,
                        std::map<std::uint64_t, std::uint64_t>* idMap = nullptr);

// Saves the fixed-step setting on entry and restores it on exit so recording
// and replay never leave normal exploration capped at the replay tick budget.
class ReplayModeGuard {
public:
    void enter(World& w) {
        if (active_) return;
        saved_ = w.fixedStepMode();
        active_ = true;
        w.setFixedStepMode(true);
    }
    void exit(World& w) {
        if (!active_) return;
        w.setFixedStepMode(saved_);
        active_ = false;
    }
    bool active() const { return active_; }

private:
    bool saved_ = false;
    bool active_ = false;
};

class ReplayRecorder {
public:
    void begin(const World& w, const Scene& s, const std::filesystem::path& basePath);
    void onCommand(const ReplayCommand& cmd);
    void onTick(const World& w);
    void stop();
    bool isRecording() const { return recording_; }
    std::filesystem::path gsimPath() const { return gsimPath_; }
    std::filesystem::path greplayPath() const { return greplayPath_; }
    void setCheckpointInterval(std::size_t ticks) { checkpointEvery_ = std::max<std::size_t>(1, ticks); }
    const std::vector<std::uint64_t>& checkpointTicks() const { return checkpointTicks_; }

private:
    bool recording_ = false;
    std::size_t checkpointEvery_ = 480;
    std::uint64_t lastCheckpointTick_ = 0;
    std::uint64_t lastTick_ = 0;
    std::filesystem::path gsimPath_;
    std::filesystem::path greplayPath_;
    std::ofstream sidecar_;
    SceneGrid grid_;
    double refRadiusUnits_ = 5000.0;
    std::vector<std::uint64_t> checkpointTicks_;
    void writeCheckpoint(const World& w);
};

class ReplayPlayer {
public:
    explicit ReplayPlayer(World& world) : world_(&world) {}

    void load(const std::filesystem::path& basePath);
    void applyDueCommands(World& w);
    void applyDueCommands() { if (world_) applyDueCommands(*world_); }
    void step();                             // exactly one SIM_DT tick
    int advanceFixed(double frameDeltaSeconds); // fixed-step catch-up with before-tick commands
    void pause() { playing_ = false; }
    void play() { playing_ = true; }
    bool isPlaying() const { return playing_; }
    std::uint64_t jumpToCheckpoint(std::uint64_t tick);
    bool atEnd() const;

    std::uint64_t endTick() const { return endTick_; }
    std::uint64_t currentCheckpointTick() const { return currentCheckpointTick_; }
    double currentCheckpointSimTime() const { return currentCheckpointSimTime_; }
    const std::vector<std::uint64_t>& checkpointTicks() const { return checkpointTicks_; }
    void setExperimentSetup(std::function<Scene(int)> fn) { experimentSetup_ = std::move(fn); }
    // 4x is the ceiling the 32-tick frame budget can sustain at 60 fps.
    void setSpeed(double factor) { speed_ = std::min(4.0, std::max(0.1, factor)); }
    double speed() const { return speed_; }

private:
    World* world_ = nullptr;
    bool playing_ = true;
    double speed_ = 1.0;
    double replayAccum_ = 0.0;
    std::uint64_t endTick_ = 0;
    std::uint64_t currentCheckpointTick_ = 0;
    double currentCheckpointSimTime_ = 0.0;
    bool haveFinalTick_ = false;
    std::size_t nextCommandIdx_ = 0;
    std::string initialScene_;
    std::vector<ReplayCommand> commands_;
    std::vector<std::uint64_t> checkpointTicks_;
    std::map<std::uint64_t, ReplayCheckpoint> checkpoints_;
    std::map<std::uint64_t, std::uint64_t> idMap_;
    std::function<Scene(int)> experimentSetup_;

    std::uint64_t remap(std::uint64_t id) const;
    void applyCommand(World& w, const ReplayCommand& cmd);
};

} // namespace gs
