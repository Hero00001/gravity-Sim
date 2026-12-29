#include "physics/replay.hpp"
#include "physics/scene.hpp"
#include "physics/constants.hpp"
#include "physics/diagnostics.hpp"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <map>
#include <sstream>
#include <string>
#include <vector>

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

using gs::CommandKind;
using gs::ReplayCommand;
using gs::ReplayPlayer;
using gs::ReplayRecorder;
using gs::Scene;
using gs::World;

struct State {
    std::vector<double> v;
};

static State snapshot(const World& w) {
    State s;
    for (const auto& b : w.bodies) {
        s.v.insert(s.v.end(), {b.position.x, b.position.y, b.position.z,
                               b.velocity.x, b.velocity.y, b.velocity.z, b.mass});
    }
    return s;
}

static void compareStates(const State& a, const State& b, const char* where) {
    CHECK(a.v.size() == b.v.size());
    const std::size_t n = std::min(a.v.size(), b.v.size());
    for (std::size_t i = 0; i < n; ++i) {
        const double scale = std::max(std::fabs(a.v[i]), std::fabs(b.v[i]));
        const double tol = 1e-9 * scale + 1e-12;
        if (std::fabs(a.v[i] - b.v[i]) > tol) {
            std::printf("FAIL %s: field %zu = %.17g vs %.17g\n", where, i, a.v[i], b.v[i]);
            ++g_failures;
        }
        ++g_checks;
    }
}

static std::string readText(const fs::path& p) {
    std::ifstream in(p, std::ios::binary);
    std::ostringstream ss;
    ss << in.rdbuf();
    return ss.str();
}

static void writeText(const fs::path& p, const std::string& text) {
    std::ofstream out(p, std::ios::binary | std::ios::trunc);
    out << text;
}

static std::map<std::uint64_t, State> recordScenario(const fs::path& base) {
    Scene s = gs::preset(1);
    s.timeScale = 1.0;
    World w;
    gs::applySceneToWorld(w, s);
    w.setFixedStepMode(true);

    std::map<std::uint64_t, ReplayCommand> script;
    script[12] = {12, CommandKind::PlaceBody, 1000, 2.0e10, 0.0, 1.0e10, 0};
    script[25] = {25, CommandKind::SetPosition, 1000, 3.0e10, 1.0e9, 2.0e10, 0};
    script[30] = {30, CommandKind::SetMass, 1000, 5.0e22, 0.0, 0.0, 0};
    script[60] = {60, CommandKind::SnapCircular, 1000, 0.0, 0.0, 0.0, 0};
    script[200] = {200, CommandKind::CancelPlace, 2000, 0.0, 0.0, 0.0, 0};
    script[300] = {300, CommandKind::SetVelocity, 1000, 100.0, 0.0, 250.0, 0};
    script[310] = {310, CommandKind::SetPosition, 1000, 2.5e10, 0.0, 1.5e10, 0};
    script[900] = {900, CommandKind::RemoveBody, 1000, 0.0, 0.0, 0.0, 0};

    ReplayRecorder rec;
    rec.setCheckpointInterval(480);
    rec.begin(w, s, base);
    std::map<std::uint64_t, std::uint64_t> idMap;
    std::map<std::uint64_t, State> checkpoints;
    checkpoints[0] = snapshot(w);
    for (std::uint64_t tick = 0; tick < 2000; ++tick) {
        CHECK(w.tick == tick);
        auto it = script.find(tick);
        if (it != script.end()) {
            rec.onCommand(it->second);
            gs::applyReplayCommand(w, it->second, &idMap);
        }
        w.step(World::SIM_DT);
        rec.onTick(w);
        if (w.tick % 480 == 0) checkpoints[w.tick] = snapshot(w);
    }
    rec.stop();
    checkpoints[w.tick] = snapshot(w);
    CHECK(!rec.isRecording());
    CHECK(fs::is_regular_file(rec.gsimPath()));
    CHECK(fs::is_regular_file(rec.greplayPath()));
    CHECK(rec.checkpointTicks().size() == 5);   // ticks 0, 480, 960, 1440, 1920
    return checkpoints;
}

static State replayWithFrames(const fs::path& base, double fd) {
    World w;
    ReplayPlayer player(w);
    player.load(base);
    CHECK(w.fixedStepMode());
    for (int guard = 0; guard < 100000 && !player.atEnd(); ++guard)
        player.advanceFixed(fd);
    CHECK(player.atEnd());
    CHECK(w.tick == player.endTick());
    return snapshot(w);
}

static std::map<std::uint64_t, State> replayTickByTick(const fs::path& base) {
    World w;
    ReplayPlayer player(w);
    player.load(base);
    std::map<std::uint64_t, State> checkpoints;
    checkpoints[0] = snapshot(w);
    while (!player.atEnd()) {
        player.applyDueCommands();
        player.step();
        if (w.tick % 480 == 0) checkpoints[w.tick] = snapshot(w);
    }
    checkpoints[w.tick] = snapshot(w);
    return checkpoints;
}

static void test_record_and_replay_frame_rate_independent() {
    const fs::path base = fs::temp_directory_path() / "sadim_replay_run";
    const auto recorded = recordScenario(base);
    const State final30 = replayWithFrames(base, 1.0 / 30.0);
    const State final240 = replayWithFrames(base, 1.0 / 240.0);
    compareStates(recorded.at(2000), final30, "recorded vs 30 fps final");
    compareStates(final30, final240, "30 vs 240 fps final");

    const auto tickByTick = replayTickByTick(base);
    CHECK(recorded.size() == tickByTick.size());
    for (const auto& [tick, state] : recorded) {
        CHECK(tickByTick.count(tick) == 1);
        if (tickByTick.count(tick))
            compareStates(state, tickByTick.at(tick), "recorded vs replay checkpoint");
    }

    // Jump-to-checkpoint restores the identical state without replaying earlier ticks.
    World jumpWorld;
    ReplayPlayer jumpPlayer(jumpWorld);
    jumpPlayer.load(base);
    CHECK(jumpPlayer.jumpToCheckpoint(960) == 960);
    compareStates(recorded.at(960), snapshot(jumpWorld), "jump 960");
    CHECK(jumpWorld.tick == 960);
    CHECK(jumpPlayer.jumpToCheckpoint(1100) == 960);
    compareStates(recorded.at(960), snapshot(jumpWorld), "jump 1100 -> 960");
    CHECK(jumpPlayer.jumpToCheckpoint(100) == 0);
    compareStates(recorded.at(0), snapshot(jumpWorld), "jump 100 -> 0");

    jumpPlayer.jumpToCheckpoint(480);
    jumpPlayer.pause();
    CHECK(!jumpPlayer.isPlaying());
    jumpPlayer.play();
    CHECK(jumpPlayer.isPlaying());

    const std::string sidecar = readText(base.string() + ".greplay");
    CHECK(sidecar.rfind("greplay 1\n", 0) == 0);
    CHECK(sidecar.find("gsim sadim_replay_run.gsim\n") != std::string::npos);
    CHECK(sidecar.find("dt 0.0020833333333333333\n") != std::string::npos);
    CHECK(sidecar.find("command 25 12 ") != std::string::npos);  // SetPosition
    CHECK(sidecar.find("command 30 3 ") != std::string::npos);   // SetMass
    CHECK(sidecar.find("command 60 5 ") != std::string::npos);   // SnapCircular
    CHECK(sidecar.find("command 900 11 ") != std::string::npos); // RemoveBody
    CHECK(sidecar.find("ids 1 2 3 4 5 6 7 8 9 10\n") != std::string::npos);
    CHECK(sidecar.find("endcheckpoint\n") != std::string::npos);
    CHECK(sidecar.find("final_tick 2000\n") != std::string::npos);
}

static void test_malformed_greplay() {
    const fs::path base = fs::temp_directory_path() / "sadim_replay_bad";
    const fs::path gsim = base.string() + ".gsim";
    const fs::path sidecar = base.string() + ".greplay";
    const std::string validGsim = gs::sceneToString(gs::preset(1));
    const std::string header = "greplay 1\ngsim sadim_replay_bad.gsim\ndt 0.0020833333333333333\n"
                               "G 6.6743e-11\nsoftening_frac 0.1\nsoftening_floor 50000\n"
                               "solver direct\ntheta 0.5\n";

    auto expectReject = [&](const std::string& content, const char* label) {
        writeText(gsim, validGsim);
        writeText(sidecar, content);
        World w;
        ReplayPlayer p(w);
        bool threw = false;
        try {
            p.load(base);
        } catch (const std::runtime_error& e) {
            threw = true;
            CHECK(std::string(e.what()).find("line ") != std::string::npos);
        }
        if (!threw) std::printf("FAIL malformed greplay accepted: %s\n", label);
        CHECK(threw);
    };

    expectReject("greplay 2\n", "bad version");
    expectReject(header + "unknown_token 42\n", "unknown token");
    expectReject(header + "command 10 99 0 0 0 0 0\n", "unknown command kind");
    expectReject(header + "command 10 1 1000 0 0\n", "truncated command");
    expectReject(header + "checkpoint 480 1 10\n" + validGsim, "unterminated checkpoint");
    expectReject(header + "checkpoint 480 1 10\n" + validGsim + "endcheckpoint\n"
                          + "checkpoint 480 2 10\n" + validGsim + "endcheckpoint\n",
                 "duplicate checkpoint");
    expectReject(header + "scenecopy 10 14\n" + validGsim + "endscenecopy\n",
                 "scenecopy without command");
    expectReject(header + "command 10 14 0 0 0 0 0\nscenecopy 10 14\n" + validGsim,
                 "unterminated scenecopy");
}

static void test_set_position_and_scene_resets() {
    World w;
    gs::applySceneToWorld(w, gs::preset(1));
    ReplayCommand pos{7, CommandKind::SetPosition, 2, 4.0e10, 5.0e9, 6.0e10, 0};
    gs::applyReplayCommand(w, pos);
    CHECK(w.bodies[1].position.x == 4.0e10);
    CHECK(w.bodies[1].position.y == 5.0e9);
    CHECK(w.bodies[1].position.z == 6.0e10);

    // A LoadScene command carries a full scene snapshot so replay stays deterministic
    // even if the quicksave file on disk changes after recording.
    const fs::path base = fs::temp_directory_path() / "sadim_replay_scenereset";
    Scene s = gs::preset(2);
    s.timeScale = 1.0;
    World live;
    gs::applySceneToWorld(live, s);
    live.setFixedStepMode(true);
    ReplayRecorder rec;
    rec.setCheckpointInterval(480);
    rec.begin(live, s, base);
    for (std::uint64_t tick = 0; tick < 600; ++tick) {
        if (tick == 100) {
            const Scene reset = gs::preset(3);
            ReplayCommand cmd{100, CommandKind::ResetSnapshot, 0, 0.0, 0.0, 0.0, 0,
                              gs::sceneToString(reset)};
            rec.onCommand(cmd);
            gs::applyReplayCommand(live, cmd);
        } else if (tick == 300) {
            const Scene loaded = gs::preset(1);
            ReplayCommand cmd{300, CommandKind::LoadScene, 0, 0.0, 0.0, 0.0, 0,
                              gs::sceneToString(loaded)};
            rec.onCommand(cmd);
            gs::applyReplayCommand(live, cmd);
        }
        live.step(World::SIM_DT);
        rec.onTick(live);
    }
    rec.stop();

    const std::string sidecar = readText(base.string() + ".greplay");
    CHECK(sidecar.find("scenecopy 100 14\n") != std::string::npos);   // ResetSnapshot
    CHECK(sidecar.find("scenecopy 300 13\n") != std::string::npos);   // LoadScene
    CHECK(sidecar.find("endscenecopy\n") != std::string::npos);

    const State expected = snapshot(live);
    World replayed;
    ReplayPlayer player(replayed);
    player.load(base);
    for (int guard = 0; guard < 10000 && !player.atEnd(); ++guard)
        player.advanceFixed(1.0 / 60.0);
    CHECK(replayed.tick == 600);
    compareStates(expected, snapshot(replayed), "scene reset commands");
}

static void test_mode_guard_restores_fixed_step() {
    World w;
    gs::ReplayModeGuard recordGuard, replayGuard;
    CHECK(!w.fixedStepMode());
    recordGuard.enter(w);
    CHECK(w.fixedStepMode());
    recordGuard.exit(w);
    CHECK(!w.fixedStepMode());

    w.setFixedStepMode(true);
    replayGuard.enter(w);
    CHECK(w.fixedStepMode());
    replayGuard.exit(w);
    CHECK(w.fixedStepMode());
    w.setFixedStepMode(false);
}

static void test_checkpoint_jump_ids_and_diagnostics() {
    const fs::path base = fs::temp_directory_path() / "sadim_replay_ids";
    Scene s = gs::preset(1);
    s.timeScale = 1.0;
    World live;
    gs::applySceneToWorld(live, s);
    live.setFixedStepMode(true);
    ReplayRecorder rec;
    rec.setCheckpointInterval(480);
    rec.begin(live, s, base);
    std::map<std::uint64_t, std::uint64_t> idMap;
    std::map<std::uint64_t, State> states;
    for (std::uint64_t tick = 0; tick < 700; ++tick) {
        if (tick == 12) {
            ReplayCommand cmd{12, CommandKind::PlaceBody, 1000, 2.0e10, 0.0, 1.0e10, 0};
            rec.onCommand(cmd);
            gs::applyReplayCommand(live, cmd, &idMap);
        } else if (tick == 100) {
            ReplayCommand cmd{100, CommandKind::RemoveBody, 3};
            rec.onCommand(cmd);
            gs::applyReplayCommand(live, cmd, &idMap);
        } else if (tick == 500) {
            ReplayCommand cmd{500, CommandKind::PlaceBody, 2000, 4.0e10, 0.0, 3.0e10, 0};
            rec.onCommand(cmd);
            gs::applyReplayCommand(live, cmd, &idMap);
        }
        live.step(World::SIM_DT);
        rec.onTick(live);
        states[tick + 1] = snapshot(live);
    }
    rec.stop();
    CHECK(live.bodies.size() == 10);   // gap at id 3, extra body id 11

    World jumped;
    ReplayPlayer player(jumped);
    player.load(base);
    CHECK(player.jumpToCheckpoint(480) == 480);
    CHECK(player.currentCheckpointTick() == 480);
    CHECK_NEAR(player.currentCheckpointSimTime(), 480.0 * World::SIM_DT, 1e-12);
    CHECK(jumped.tick == 480);
    CHECK(jumped.bodies.size() == 9);
    bool hasGap = true, hasTen = false;
    for (const auto& b : jumped.bodies) {
        if (b.id == 3) hasGap = false;
        if (b.id == 10) hasTen = true;
    }
    CHECK(hasGap);
    CHECK(hasTen);
    CHECK(jumped.nextId == 11);
    compareStates(states.at(480), snapshot(jumped), "checkpoint with id gaps");

    // Commands after the checkpoint must still target the right bodies.
    for (int i = 0; i < 220 && !player.atEnd(); ++i) {
        player.applyDueCommands();
        player.step();
    }
    CHECK(jumped.tick == 700);
    compareStates(states.at(700), snapshot(jumped), "replay after jump with id gaps");

    // Diagnostics history before the jump is kept and rebased on the checkpoint baseline.
    World diagWorld;
    ReplayPlayer diagPlayer(diagWorld);
    diagPlayer.load(base);
    diagPlayer.jumpToCheckpoint(480);
    gs::Diagnostics diag;
    diag.begin(diagWorld, 0);
    for (int i = 0; i < 5; ++i) {
        diagWorld.step(World::SIM_DT);
        diag.sample(diagWorld, 0);
    }
    const auto prior = diag.history;
    CHECK(prior.size() == 6);
    // Rewind to the checkpoint: only samples up to the checkpoint time survive,
    // and the checkpoint state becomes the new zero-drift baseline.
    diagPlayer.jumpToCheckpoint(480);
    diag.begin(diagWorld, 0);
    diag.history = prior;
    diag.rebaseHistory(diagWorld, 0, diagPlayer.currentCheckpointSimTime());
    CHECK(diag.history.size() == 2);   // baseline at checkpoint + appended checkpoint sample
    for (const auto& s : diag.history) CHECK(s.t <= diagPlayer.currentCheckpointSimTime() + 1e-12);
    CHECK(std::fabs(diag.history.back().dE_rel) < 1e-12);
    CHECK(std::fabs(diag.history.back().dL_rel) < 1e-12);
}

static void test_final_tick_clamp() {
    const fs::path base = fs::temp_directory_path() / "sadim_replay_final";
    const std::string gsim = gs::sceneToString(gs::preset(1));
    const std::string header = "greplay 1\ngsim sadim_replay_final.gsim\n"
                               "dt 0.0020833333333333333\nG 6.6743e-11\n"
                               "softening_frac 0.1\nsoftening_floor 50000\n"
                               "solver direct\ntheta 0.5\n";
    fs::path gsimPath = base;
    gsimPath.replace_extension(".gsim");
    fs::path sidecarPath = base;
    sidecarPath.replace_extension(".greplay");
    writeText(gsimPath, gsim);
    writeText(sidecarPath, header + "command 30 1 1000 1 2 3 0\nfinal_tick 10\n");

    World w;
    ReplayPlayer player(w);
    player.load(base);
    CHECK(player.endTick() == 10);
    for (int i = 0; i < 20; ++i) player.advanceFixed(1.0);
    CHECK(w.tick == 10);
    CHECK(player.atEnd());
    CHECK(w.bodies.size() == 9);   // command at tick 30 never applied
}

static void test_scene_reset_command_keeps_timeline() {
    const fs::path base = fs::temp_directory_path() / "sadim_replay_reset";
    const std::string gsim = gs::sceneToString(gs::preset(1));
    const std::string header = "greplay 1\ngsim sadim_replay_reset.gsim\n"
                               "dt 0.0020833333333333333\nG 6.6743e-11\n"
                               "softening_frac 0.1\nsoftening_floor 50000\n"
                               "solver direct\ntheta 0.5\n";
    fs::path gsimPath = base;
    gsimPath.replace_extension(".gsim");
    fs::path sidecarPath = base;
    sidecarPath.replace_extension(".greplay");
    writeText(gsimPath, gsim);
    // Reset at tick 5, then a body is placed at tick 6 and the run ends at tick 10.
    writeText(sidecarPath, header +
        "command 5 9 0 0 0 0 1\n"
        "scenecopy 5 9\n" + gsim + "endscenecopy\n"
        "command 6 1 1000 4.0e10 0 3.0e10 0\n"
        "final_tick 10\n");

    World w;
    ReplayPlayer player(w);
    player.load(base);
    CHECK(player.endTick() == 10);
    for (int i = 0; i < 10 && !player.atEnd(); ++i) {
        player.applyDueCommands();
        player.step();
    }
    CHECK(w.tick == 10);
    CHECK(w.bodies.size() == 10);   // preset reload + one placed body at tick 6
    CHECK(player.atEnd());
    fs::remove(gsimPath);
    fs::remove(sidecarPath);
}

static void test_duplicate_checkpoint_ids_rejected() {
    const fs::path base = fs::temp_directory_path() / "sadim_replay_dupids";
    const std::string gsim = gs::sceneToString(gs::preset(2));
    const std::string header = "greplay 1\ngsim sadim_replay_dupids.gsim\n"
                               "dt 0.0020833333333333333\nG 6.6743e-11\n"
                               "softening_frac 0.1\nsoftening_floor 50000\n"
                               "solver direct\ntheta 0.5\n";
    fs::path gsimPath = base;
    gsimPath.replace_extension(".gsim");
    fs::path sidecarPath = base;
    sidecarPath.replace_extension(".greplay");
    writeText(gsimPath, gsim);
    writeText(sidecarPath, header +
        "checkpoint 480 1.0 4\n" + gsim + "ids 1 1 2 3\nendcheckpoint\n"
        "final_tick 480\n");

    World w;
    ReplayPlayer player(w);
    bool threw = false;
    try {
        player.load(base);
    } catch (const std::exception& e) {
        threw = std::string(e.what()).find("duplicate body id") != std::string::npos;
    }
    CHECK(threw);
    fs::remove(gsimPath);
    fs::remove(sidecarPath);
}

int main() {
    test_record_and_replay_frame_rate_independent();
    test_set_position_and_scene_resets();
    test_scene_reset_command_keeps_timeline();
    test_duplicate_checkpoint_ids_rejected();
    test_mode_guard_restores_fixed_step();
    test_checkpoint_jump_ids_and_diagnostics();
    test_final_tick_clamp();
    test_malformed_greplay();
    if (g_failures) { std::printf("%d failure(s) out of %d assertions\n", g_failures, g_checks); return 1; }
    std::printf("all replay tests passed (%d assertions)\n", g_checks);
    return 0;
}
