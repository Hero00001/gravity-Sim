#include "physics/replay.hpp"
#include "physics/constants.hpp"
#include "physics/orbital_elements.hpp"
#include <algorithm>
#include <cmath>
#include <iomanip>
#include <locale>
#include <sstream>
#include <stdexcept>

namespace fs = std::filesystem;
namespace gs {

namespace {

fs::path baseWithoutExtension(const fs::path& p) {
    const auto ext = p.extension().string();
    if (ext == ".gsim" || ext == ".greplay") {
        fs::path out = p;
        out.replace_extension();
        return out;
    }
    return p;
}

double requireFinite(double v, int lineNo, const char* what) {
    if (!std::isfinite(v))
        throw std::runtime_error("non-finite " + std::string(what) + " at line " + std::to_string(lineNo));
    return v;
}

} // namespace

void ReplayRecorder::begin(const World& w, const Scene& s, const fs::path& basePath) {
    const fs::path base = baseWithoutExtension(basePath);
    gsimPath_ = base;
    gsimPath_.replace_extension(".gsim");
    greplayPath_ = base;
    greplayPath_.replace_extension(".greplay");

    std::error_code ec;
    if (!gsimPath_.parent_path().empty()) {
        fs::create_directories(gsimPath_.parent_path(), ec);
        if (ec) throw std::runtime_error("cannot create replay directory: " + ec.message());
    }
    if (!saveScene(s, gsimPath_.string()))
        throw std::runtime_error("cannot write scene file: " + gsimPath_.string());

    sidecar_.open(greplayPath_, std::ios::out | std::ios::binary | std::ios::trunc);
    if (!sidecar_) throw std::runtime_error("cannot open replay sidecar: " + greplayPath_.string());
    sidecar_.imbue(std::locale::classic());
    sidecar_ << std::setprecision(17);
    sidecar_ << "greplay 1\n";
    sidecar_ << "gsim " << gsimPath_.filename().string() << "\n";
    sidecar_ << "dt " << World::SIM_DT << "\n";
    sidecar_ << "G " << G << "\n";
    sidecar_ << "softening_frac " << w.config.softeningFrac << "\n";
    sidecar_ << "softening_floor " << w.config.softeningFloor << "\n";
    sidecar_ << "solver " << (w.bodies.size() > 64 ? "barnes-hut" : "direct") << "\n";
    sidecar_ << "theta 0.5\n";

    grid_ = s.grid;
    refRadiusUnits_ = s.refRadiusUnits;
    recording_ = true;
    checkpointTicks_.clear();
    lastCheckpointTick_ = w.tick;
    lastTick_ = w.tick;
    writeCheckpoint(w);   // tick 0 makes jump-to-start instant
}

void ReplayRecorder::onCommand(const ReplayCommand& cmd) {
    if (!recording_ || !sidecar_) return;
    sidecar_ << "command " << cmd.tick << ' ' << std::uint32_t(cmd.kind) << ' '
             << cmd.bodyId << ' ' << cmd.p1 << ' ' << cmd.p2 << ' ' << cmd.p3 << ' '
             << cmd.flags << '\n';
    if (!cmd.sceneSnapshot.empty()) {
        sidecar_ << "scenecopy " << cmd.tick << ' ' << std::uint32_t(cmd.kind) << '\n';
        sidecar_ << cmd.sceneSnapshot;
        if (cmd.sceneSnapshot.back() != '\n') sidecar_ << '\n';
        sidecar_ << "endscenecopy\n";
    }
}

void ReplayRecorder::writeCheckpoint(const World& w) {
    if (!recording_ || !sidecar_) return;
    const Scene snap = snapshotFromWorld(w, "checkpoint", grid_, refRadiusUnits_);
    sidecar_ << "checkpoint " << w.tick << ' ' << w.simTime << ' ' << w.nextId << '\n';
    const std::string body = sceneToString(snap);
    sidecar_ << body;
    if (!body.empty() && body.back() != '\n') sidecar_ << '\n';
    sidecar_ << "ids";
    for (const auto& b : w.bodies) sidecar_ << ' ' << b.id;
    sidecar_ << "\nendcheckpoint\n";
    checkpointTicks_.push_back(w.tick);
    lastCheckpointTick_ = w.tick;
}

void ReplayRecorder::onTick(const World& w) {
    if (!recording_ || !sidecar_) return;
    lastTick_ = w.tick;
    if (w.tick > lastCheckpointTick_ && w.tick % checkpointEvery_ == 0)
        writeCheckpoint(w);
}

void ReplayRecorder::stop() {
    if (!recording_) return;
    sidecar_ << "final_tick " << lastTick_ << '\n';
    sidecar_.close();
    recording_ = false;
}

std::uint64_t ReplayPlayer::remap(std::uint64_t id) const {
    if (id == 0) return 0;
    const auto it = idMap_.find(id);
    return (it == idMap_.end()) ? id : it->second;
}

void applyReplayCommand(World& w, const ReplayCommand& cmd,
                        std::map<std::uint64_t, std::uint64_t>* idMap) {
    auto mapId = [idMap](std::uint64_t id) -> std::uint64_t {
        if (id == 0 || !idMap) return id;
        const auto it = idMap->find(id);
        return (it == idMap->end()) ? id : it->second;
    };
    switch (cmd.kind) {
        case CommandKind::None:
            break;
        case CommandKind::PlaceBody: {
            Body b;
            b.mass = 1.0e22;
            b.density = 3344.0;
            b.color = {0.9f, 0.4f, 0.2f, 1.0f};
            b.position = {cmd.p1, cmd.p2, cmd.p3};
            b.ghost = (cmd.flags & 1u) != 0;
            const std::uint64_t id = w.spawn(b);
            if (cmd.bodyId != 0 && idMap) (*idMap)[cmd.bodyId] = id;
            break;
        }
        case CommandKind::CancelPlace:
        case CommandKind::RemoveBody:
            w.removeById(mapId(cmd.bodyId));
            break;
        case CommandKind::SetMass:
            for (auto& b : w.bodies)
                if (b.id == mapId(cmd.bodyId)) { b.mass = cmd.p1; break; }
            break;
        case CommandKind::SetVelocity:
            for (auto& b : w.bodies)
                if (b.id == mapId(cmd.bodyId)) { b.velocity = {cmd.p1, cmd.p2, cmd.p3}; break; }
            break;
        case CommandKind::SetPosition:
            for (auto& b : w.bodies)
                if (b.id == mapId(cmd.bodyId)) { b.position = {cmd.p1, cmd.p2, cmd.p3}; break; }
            break;
        case CommandKind::SnapCircular:
        case CommandKind::SnapEscape: {
            OrbitalAnalyzer analyzer;
            for (auto& b : w.bodies)
                if (b.id == mapId(cmd.bodyId)) {
                    analyzer.snapVelocity(b, w, cmd.kind == CommandKind::SnapCircular
                                                   ? SnapKind::Circular : SnapKind::Escape);
                    break;
                }
            break;
        }
        case CommandKind::TogglePause:
            w.paused = (cmd.flags & 1u) != 0;
            break;
        case CommandKind::SingleStep:
            w.step(World::SIM_DT);
            break;
        case CommandKind::LoadScene:
        case CommandKind::ResetSnapshot:
            if (!cmd.sceneSnapshot.empty()) {
                applySceneToWorld(w, sceneFromString(cmd.sceneSnapshot));
                w.setFixedStepMode(true);
                w.paused = (cmd.flags & 1u) != 0;
                w.tick = cmd.tick;
                if (idMap) idMap->clear();
            }
            break;
        case CommandKind::LoadPreset:
            applySceneToWorld(w, preset(int(cmd.flags & 0xffu)));
            w.setFixedStepMode(true);
            w.paused = (cmd.flags & 0x100u) != 0;
            w.tick = cmd.tick;
            if (idMap) idMap->clear();
            break;
        case CommandKind::LoadExperiment:
            break;   // resolved by the player's experiment setup hook
    }
}

void ReplayPlayer::applyCommand(World& w, const ReplayCommand& cmd) {
    if (cmd.kind == CommandKind::LoadExperiment) {
        if (experimentSetup_) {
            applySceneToWorld(w, experimentSetup_(int(cmd.flags)));
            w.setFixedStepMode(true);
            w.tick = cmd.tick;
            idMap_.clear();
        }
        return;
    }
    applyReplayCommand(w, cmd, &idMap_);
    if (cmd.kind == CommandKind::TogglePause) playing_ = !w.paused;
}

void ReplayPlayer::applyDueCommands(World& w) {
    bool progress = true;
    while (progress) {
        progress = false;
        while (nextCommandIdx_ < commands_.size() && commands_[nextCommandIdx_].tick < w.tick)
            ++nextCommandIdx_;
        if (nextCommandIdx_ < commands_.size() && commands_[nextCommandIdx_].tick <= endTick_ &&
            commands_[nextCommandIdx_].tick == w.tick) {
            const ReplayCommand cmd = commands_[nextCommandIdx_++];
            applyCommand(w, cmd);
            progress = true;
        }
    }
}

void ReplayPlayer::step() {
    if (world_) world_->step(World::SIM_DT);
}

int ReplayPlayer::advanceFixed(double frameDeltaSeconds) {
    if (!world_) return 0;
    double fd = frameDeltaSeconds;
    if (fd > world_->config.maxFrameDelta) fd = world_->config.maxFrameDelta;
    if (fd < 0.0) fd = 0.0;

    // Playback runs at real time by default (one sim-second per wall second) at any
    // frame rate; the speed multiplier scales wall-clock pace without changing ticks.
    fd *= speed_;
    const int stepCap = world_->config.maxStepsPerFrame * 4;
    const double maxDebt = double(stepCap) * World::SIM_DT;
    replayAccum_ = std::min(std::max(0.0, replayAccum_), maxDebt);
    const double owed = replayAccum_ + fd;
    const double wanted = std::min<double>(owed / World::SIM_DT + 1e-9, double(stepCap));
    const int steps = int(wanted);
    const std::uint64_t remaining = (world_->tick < endTick_) ? (endTick_ - world_->tick) : 0;
    const int limit = int(std::min<std::uint64_t>(remaining, std::uint64_t(steps)));
    int executed = 0;
    for (int i = 0; i < limit && !atEnd(); ++i) {
        applyDueCommands(*world_);
        if (playing_ && !world_->paused) {
            step();
            ++executed;
        }
    }
    replayAccum_ = std::min(std::max(0.0, owed - double(executed) * World::SIM_DT), maxDebt);
    return executed;
}

bool ReplayPlayer::atEnd() const {
    if (!world_) return true;
    return world_->tick >= endTick_;
}

std::uint64_t ReplayPlayer::jumpToCheckpoint(std::uint64_t tick) {
    if (!world_) return 0;
    auto it = checkpoints_.upper_bound(tick);
    if (it == checkpoints_.begin()) {
        applySceneToWorld(*world_, sceneFromString(initialScene_));
        const auto first = checkpoints_.find(0);
        if (first != checkpoints_.end() && first->second.bodyIds.size() == world_->bodies.size())
            for (std::size_t i = 0; i < world_->bodies.size(); ++i)
                world_->bodies[i].id = first->second.bodyIds[i];
        world_->setFixedStepMode(true);
        world_->paused = false;
        replayAccum_ = 0.0;
        idMap_.clear();
        nextCommandIdx_ = 0;
        currentCheckpointTick_ = 0;
        currentCheckpointSimTime_ = 0.0;
        return 0;
    }
    --it;
    const ReplayCheckpoint& cp = it->second;
    applySceneToWorld(*world_, sceneFromString(cp.sceneSnapshot));
    if (cp.bodyIds.size() == world_->bodies.size()) {
        for (std::size_t i = 0; i < world_->bodies.size(); ++i) {
            world_->bodies[i].id = cp.bodyIds[i];
            idMap_[cp.bodyIds[i]] = cp.bodyIds[i];
        }
    } else {
        idMap_.clear();
    }
    world_->setFixedStepMode(true);
    world_->tick = cp.tick;
    world_->simTime = cp.simTime;
    world_->nextId = cp.nextId;
    world_->paused = false;
    replayAccum_ = 0.0;
    nextCommandIdx_ = 0;
    while (nextCommandIdx_ < commands_.size() && commands_[nextCommandIdx_].tick < cp.tick)
        ++nextCommandIdx_;
    currentCheckpointTick_ = cp.tick;
    currentCheckpointSimTime_ = cp.simTime;
    return cp.tick;
}

void ReplayPlayer::load(const fs::path& basePath) {
    if (!world_) throw std::runtime_error("replay player has no world");
    const fs::path base = baseWithoutExtension(basePath);
    fs::path gsimPath = base;
    gsimPath.replace_extension(".gsim");
    fs::path greplayPath = base;
    greplayPath.replace_extension(".greplay");

    {
        std::ifstream in(gsimPath, std::ios::binary);
        if (!in) throw std::runtime_error("cannot open replay scene: " + gsimPath.string());
        std::ostringstream buf;
        buf << in.rdbuf();
        initialScene_ = buf.str();
    }
    std::ifstream in(greplayPath, std::ios::binary);
    if (!in) throw std::runtime_error("cannot open replay sidecar: " + greplayPath.string());

    commands_.clear();
    checkpoints_.clear();
    checkpointTicks_.clear();
    idMap_.clear();
    replayAccum_ = 0.0;
    nextCommandIdx_ = 0;
    endTick_ = 0;
    currentCheckpointTick_ = 0;
    currentCheckpointSimTime_ = 0.0;
    haveFinalTick_ = false;
    playing_ = true;

    std::string line;
    int lineNo = 0;
    bool haveHeader = false;
    auto fail = [&](const std::string& reason) -> void {
        throw std::runtime_error(reason + " at line " + std::to_string(lineNo));
    };

    while (std::getline(in, line)) {
        ++lineNo;
        if (!line.empty() && line.back() == '\r') line.pop_back();
        std::istringstream ss(line);
        ss.imbue(std::locale::classic());
        std::string tok;
        if (!(ss >> tok)) continue;

        if (!haveHeader) {
            if (tok != "greplay") fail("expected greplay header");
            int version = 0;
            std::string extra;
            if (!(ss >> version) || version != 1 || (ss >> extra))
                fail("unsupported greplay version");
            haveHeader = true;
            continue;
        }

        if (tok == "command") {
            ReplayCommand cmd;
            std::uint32_t kind = 0;
            if (!(ss >> cmd.tick >> kind >> cmd.bodyId >> cmd.p1 >> cmd.p2 >> cmd.p3 >> cmd.flags))
                fail("bad command line");
            std::string extra;
            if (ss >> extra) fail("unexpected token on command line: " + extra);
            if (kind > std::uint32_t(CommandKind::ResetSnapshot))
                fail("unknown command kind: " + std::to_string(kind));
            requireFinite(cmd.p1, lineNo, "command p1");
            requireFinite(cmd.p2, lineNo, "command p2");
            requireFinite(cmd.p3, lineNo, "command p3");
            cmd.kind = static_cast<CommandKind>(kind);
            commands_.push_back(cmd);
        } else if (tok == "scenecopy") {
            std::uint64_t tick = 0;
            std::uint32_t kind = 0;
            std::string extra;
            if (!(ss >> tick >> kind) || (ss >> extra)) fail("bad scenecopy header");
            if (kind > std::uint32_t(CommandKind::ResetSnapshot))
                fail("unknown scenecopy kind");
            std::ostringstream block;
            bool closed = false;
            while (std::getline(in, line)) {
                ++lineNo;
                if (!line.empty() && line.back() == '\r') line.pop_back();
                if (line == "endscenecopy") { closed = true; break; }
                std::istringstream inner(line);
                std::string innerTok;
                if (inner >> innerTok) {
                    if (innerTok == "scenecopy" || innerTok == "checkpoint" ||
                        innerTok == "command" || innerTok == "final_tick" || innerTok == "greplay")
                        fail("unterminated scenecopy block");
                }
                block << line << '\n';
            }
            if (!closed) fail("unterminated scenecopy block");
            try {
                (void)sceneFromString(block.str());
            } catch (const std::exception& e) {
                fail(std::string("bad scenecopy scene: ") + e.what());
            }
            bool matched = false;
            for (auto it = commands_.rbegin(); it != commands_.rend(); ++it) {
                if (it->tick == tick && std::uint32_t(it->kind) == kind && it->sceneSnapshot.empty()) {
                    it->sceneSnapshot = block.str();
                    matched = true;
                    break;
                }
            }
            if (!matched) fail("scenecopy without matching command");
        } else if (tok == "checkpoint") {
            ReplayCheckpoint cp;
            std::string extra;
            if (!(ss >> cp.tick >> cp.simTime >> cp.nextId) || (ss >> extra))
                fail("bad checkpoint header");
            requireFinite(cp.simTime, lineNo, "checkpoint simTime");
            std::ostringstream block;
            bool haveIds = false;
            bool closed = false;
            while (std::getline(in, line)) {
                ++lineNo;
                if (!line.empty() && line.back() == '\r') line.pop_back();
                if (line == "endcheckpoint") { closed = true; break; }
                std::istringstream inner(line);
                std::string innerTok;
                if (inner >> innerTok) {
                    if (innerTok == "checkpoint" || innerTok == "command" ||
                        innerTok == "final_tick" || innerTok == "greplay" ||
                        innerTok == "scenecopy")
                        fail("unterminated checkpoint block");
                    if (innerTok == "ids") {
                        if (haveIds) fail("duplicate ids line in checkpoint");
                        haveIds = true;
                        std::uint64_t id = 0;
                        while (inner >> id) {
                            if (id == 0) fail("checkpoint body id must be positive");
                            if (std::find(cp.bodyIds.begin(), cp.bodyIds.end(), id) != cp.bodyIds.end())
                                fail("duplicate body id in checkpoint");
                            cp.bodyIds.push_back(id);
                        }
                        continue;
                    }
                }
                block << line << '\n';
            }
            if (!closed) fail("unterminated checkpoint block");
            Scene cpScene;
            try {
                cpScene = sceneFromString(block.str());
            } catch (const std::exception& e) {
                fail(std::string("bad checkpoint scene: ") + e.what());
            }
            if (haveIds && cp.bodyIds.size() != cpScene.bodies.size())
                fail("checkpoint ids count does not match body count");
            cp.sceneSnapshot = block.str();
            if (checkpoints_.count(cp.tick)) fail("duplicate checkpoint tick");
            checkpoints_[cp.tick] = cp;
            checkpointTicks_.push_back(cp.tick);
            if (!haveFinalTick_) endTick_ = std::max(endTick_, cp.tick);
        } else if (tok == "final_tick") {
            std::uint64_t t = 0;
            std::string extra;
            if (!(ss >> t) || (ss >> extra)) fail("bad final_tick line");
            endTick_ = t;
            haveFinalTick_ = true;
        } else if (tok == "gsim" || tok == "solver") {
            std::string value;
            if (!(ss >> value)) fail("missing value on " + tok + " line");
            std::string extra;
            if (ss >> extra) fail("unexpected token on " + tok + " line");
        } else if (tok == "dt" || tok == "G" || tok == "softening_frac" ||
                   tok == "softening_floor" || tok == "theta") {
            double value = 0.0;
            if (!(ss >> value)) fail("bad value on " + tok + " line");
            std::string extra;
            if (ss >> extra) fail("unexpected token on " + tok + " line");
            (void)requireFinite(value, lineNo, tok.c_str());
        } else {
            fail("unknown greplay token: " + tok);
        }
    }
    if (!haveHeader) throw std::runtime_error("missing greplay header at line " + std::to_string(lineNo));

    if (!haveFinalTick_) {
        for (const auto& cmd : commands_) endTick_ = std::max(endTick_, cmd.tick);
    }
    std::stable_sort(commands_.begin(), commands_.end(),
                     [](const ReplayCommand& a, const ReplayCommand& b) { return a.tick < b.tick; });

    const Scene initial = sceneFromString(initialScene_);
    applySceneToWorld(*world_, initial);
    world_->setFixedStepMode(true);
    world_->paused = false;
}

} // namespace gs
