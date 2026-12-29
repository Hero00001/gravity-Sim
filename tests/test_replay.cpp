#include "physics/replay.hpp"
#include "physics/scene.hpp"
#include "physics/constants.hpp"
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
    script[30] = {30, CommandKind::SetMass, 1000, 5.0e22, 0.0, 0.0, 0};
    script[60] = {60, CommandKind::SnapCircular, 1000, 0.0, 0.0, 0.0, 0};
    script[200] = {200, CommandKind::CancelPlace, 2000, 0.0, 0.0, 0.0, 0};
    script[300] = {300, CommandKind::SetVelocity, 1000, 100.0, 0.0, 250.0, 0};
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
    CHECK(sidecar.find("command 30 3 ") != std::string::npos);   // SetMass
    CHECK(sidecar.find("command 60 5 ") != std::string::npos);   // SnapCircular
    CHECK(sidecar.find("command 900 11 ") != std::string::npos); // RemoveBody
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
}

int main() {
    test_record_and_replay_frame_rate_independent();
    test_malformed_greplay();
    if (g_failures) { std::printf("%d failure(s) out of %d assertions\n", g_failures, g_checks); return 1; }
    std::printf("all replay tests passed (%d assertions)\n", g_checks);
    return 0;
}
