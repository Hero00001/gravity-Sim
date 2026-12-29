#include "ui/ui.hpp"
#include "core/logger.hpp"
#include "core/paths.hpp"
#include "physics/constants.hpp"
#include "physics/diagnostics.hpp"
#include "physics/orbital_elements.hpp"
#include "physics/scene.hpp"
#include "physics/world.hpp"
#include "app/input.hpp"
#include "render/grid.hpp"

#include <imgui.h>
#include <imgui_impl_glfw.h>
#include <imgui_impl_opengl3.h>
#include <implot.h>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <filesystem>

namespace fs = std::filesystem;
namespace gs::ui {

namespace {

constexpr double kAu = 1.495978707e11;
constexpr double kDay = 86400.0;
constexpr double kYear = 365.25 * 86400.0;
constexpr double kSolarMass = 1.98847e30;

std::string fmtDuration(double s) {
    if (!std::isfinite(s)) return "n/a";
    const double a = std::fabs(s);
    char buf[64];
    if (a >= 1e6 * kYear) std::snprintf(buf, sizeof(buf), "%.3g Myr", s / (1e6 * kYear));
    else if (a >= kYear) std::snprintf(buf, sizeof(buf), "%.3g yr", s / kYear);
    else if (a >= kDay) std::snprintf(buf, sizeof(buf), "%.2f d", s / kDay);
    else if (a >= 3600.0) std::snprintf(buf, sizeof(buf), "%.2f h", s / 3600.0);
    else if (a >= 60.0) std::snprintf(buf, sizeof(buf), "%.2f min", s / 60.0);
    else std::snprintf(buf, sizeof(buf), "%.2f s", s);
    return buf;
}

std::string fmtLength(double m) {
    char buf[64];
    if (m >= 1e10) std::snprintf(buf, sizeof(buf), "%.4g AU", m / kAu);
    else std::snprintf(buf, sizeof(buf), "%.4g km", m / 1000.0);
    return buf;
}

fs::path firstExisting(std::initializer_list<fs::path> candidates) {
    std::error_code ec;
    for (const auto& p : candidates)
        if (fs::exists(p, ec)) return p;
    return {};
}

const gs::Body* findBody(const gs::World& w, std::uint64_t id) {
    for (const auto& b : w.bodies)
        if (b.id == id) return &b;
    return nullptr;
}

} // namespace

bool SadimUi::init(GLFWwindow* win) {
    IMGUI_CHECKVERSION();
    ImGui::CreateContext();
    ImPlot::CreateContext();

    ImGuiIO& io = ImGui::GetIO();
    const fs::path ini = gs::core::Paths::dataDir() / "imgui.ini";
    std::error_code ec;
    fs::create_directories(ini.parent_path(), ec);
    iniPath_ = ini.string();
    io.IniFilename = iniPath_.c_str();

    ImGui_ImplGlfw_InitForOpenGL(win, false);
    ImGui_ImplOpenGL3_Init("#version 330");
    theme_.applyImGuiStyle();

    const fs::path exe = gs::core::Paths::exeDir();
    const fs::path devRoot = exe.parent_path().parent_path();
    const fs::path fontDir = firstExisting({exe / "fonts", devRoot / "third_party" / "fonts"});
    const fs::path wordmark = firstExisting({
        exe / "assets" / "sadim_wordmark.png",
        devRoot / "third_party" / "assets" / "sadim_wordmark.png"});
    if (fontDir.empty() || wordmark.empty()) {
        GS_LOG_ERROR("bundled font or wordmark asset not found");
        return false;
    }
    if (!fonts_.build(fontDir.string().c_str(), wordmark.string().c_str()))
        GS_LOG_WARN("font or wordmark build fell back to defaults");

    loadPrefs();
    lastSaveCounter_ = 0;
    return true;
}

void SadimUi::shutdown() {
    savePrefs();
    fonts_.destroy();
    ImGui_ImplOpenGL3_Shutdown();
    ImGui_ImplGlfw_Shutdown();
    ImPlot::DestroyContext();
    ImGui::DestroyContext();
}

void SadimUi::feedImGuiEvents(GLFWwindow* win, const std::vector<gs::app::EventQueue::Event>& events) {
    using Type = gs::app::EventQueue::Type;
    for (const auto& e : events) {
        switch (e.type) {
            case Type::Key:
                ImGui_ImplGlfw_KeyCallback(win, e.a, 0, e.b, e.c);
                break;
            case Type::MouseButton:
                ImGui_ImplGlfw_MouseButtonCallback(win, e.a, e.b, 0);
                break;
            case Type::Cursor:
                ImGui_ImplGlfw_CursorPosCallback(win, e.x, e.y);
                break;
            case Type::Scroll:
                ImGui_ImplGlfw_ScrollCallback(win, e.x, e.y);
                break;
            case Type::Focus:
                ImGui_ImplGlfw_WindowFocusCallback(win, e.a);
                break;
            case Type::Char:
                ImGui_ImplGlfw_CharCallback(win, static_cast<unsigned int>(e.a));
                break;
        }
    }
}

void SadimUi::beginFrame() {
    ImGui_ImplOpenGL3_NewFrame();
    ImGui_ImplGlfw_NewFrame();
    ImGui::NewFrame();
}

void SadimUi::endFrame() {
    ImGui::Render();
    ImGui_ImplOpenGL3_RenderDrawData(ImGui::GetDrawData());
}

bool SadimUi::wantsMouse() const {
    return ImGui::GetIO().WantCaptureMouse;
}

bool SadimUi::wantsKeyboard() const {
    return ImGui::GetIO().WantCaptureKeyboard;
}

void SadimUi::pushToast(const std::string& message, bool error) {
    toasts_.push_back({message, error, clock_ + 6.0});
}

void SadimUi::setMode(UiMode mode, gs::app::Input& input) {
    mode_ = mode;
    input.setPanelsVisible(mode != UiMode::Explore);
    if (mode == UiMode::Lab) {
        // Lab measurements start on a flat sheet; the bent grid stays available as an opt-in illustration.
        input.setGridMode(gs::render::GridMode::Flat);
    }
}

void SadimUi::loadPrefs() {
    std::ifstream in(gs::core::Paths::dataDir() / "ui_prefs.txt");
    std::string key;
    int value = 0;
    while (in >> key >> value) {
        if (key == "ribbon_dismissed" && value == 1) ribbonOpen_ = false;
    }
}

void SadimUi::savePrefs() const {
    const fs::path path = gs::core::Paths::dataDir() / "ui_prefs.txt";
    std::error_code ec;
    fs::create_directories(path.parent_path(), ec);
    std::ofstream out(path);
    out << "ribbon_dismissed " << (ribbonOpen_ ? 0 : 1) << '\n';
}

void SadimUi::draw(UiContext& ctx) {
    if (!ctx.world || !ctx.input || !ctx.diag) return;
    ImGuiIO& io = ImGui::GetIO();
    clock_ += io.DeltaTime > 0.0f ? io.DeltaTime : 1.0f / 60.0f;

    drawTopBar(ctx);
    if (ctx.input->hudVisible()) {
        drawLeftDrawer(ctx);
        drawRightDrawer(ctx);
        drawBottomDock(ctx);
    }
    if (ribbonOpen_) drawRibbon(ctx);
    if (ctx.input->helpVisible()) drawKeyReference(ctx);
    drawToasts();

    if (ctx.input->saveAttemptId() != lastSaveCounter_) {
        lastSaveCounter_ = ctx.input->saveAttemptId();
        if (!ctx.input->lastSaveOk())
            pushToast("Save / load failed — see sadim.log for details", true);
    }
}

void SadimUi::drawTopBar(UiContext& ctx) {
    ImGuiIO& io = ImGui::GetIO();
    ImGui::SetNextWindowPos(ImVec2(0.0f, 0.0f), ImGuiCond_Always);
    ImGui::SetNextWindowSize(ImVec2(io.DisplaySize.x, 44.0f), ImGuiCond_Always);
    const ImGuiWindowFlags flags = ImGuiWindowFlags_NoTitleBar | ImGuiWindowFlags_NoResize |
                                   ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoSavedSettings |
                                   ImGuiWindowFlags_NoCollapse | ImGuiWindowFlags_NoScrollbar;
    if (ImGui::Begin("##sadim_topbar", nullptr, flags)) {
        if (fonts_.wordmarkTex != 0) {
            const float h = 26.0f;
            const float w = h * float(fonts_.wordmarkW) / float(std::max(fonts_.wordmarkH, 1));
            ImGui::Image(ImTextureID(fonts_.wordmarkTex), ImVec2(w, h));
            ImGui::SameLine();
            ImGui::TextDisabled("sadim");
        }

        ImGui::SameLine(0.0f, 18.0f);
        if (ImGui::RadioButton("Explore", mode_ == UiMode::Explore)) setMode(UiMode::Explore, *ctx.input);
        ImGui::SameLine();
        if (ImGui::RadioButton("Lab", mode_ == UiMode::Lab)) setMode(UiMode::Lab, *ctx.input);
        ImGui::SameLine();
        if (ImGui::RadioButton("Validate", mode_ == UiMode::Validate)) setMode(UiMode::Validate, *ctx.input);

        ImGui::SameLine(0.0f, 22.0f);
        ImGui::TextUnformatted(ctx.input->sceneName().c_str());
        ImGui::SameLine(0.0f, 16.0f);
        ImGui::TextDisabled("BODIES");
        ImGui::SameLine(0.0f, 6.0f);
        ImGui::Text("%d", int(ctx.world->bodies.size()));
        ImGui::SameLine(0.0f, 12.0f);
        ImGui::TextDisabled("SIM TIME");
        ImGui::SameLine(0.0f, 6.0f);
        ImGui::TextUnformatted(fmtDuration(ctx.world->simTime).c_str());

        if (ctx.recorder && ctx.recorder->isRecording()) {
            ImGui::SameLine(0.0f, 12.0f);
            ImGui::TextColored(ImVec4(1.0f, 0.45f, 0.4f, 1.0f), "REC  tick %llu",
                               (unsigned long long)ctx.world->tick);
        } else if (ctx.replayActive && ctx.player) {
            ImGui::SameLine(0.0f, 12.0f);
            ImGui::TextDisabled("REPLAY  tick %llu", (unsigned long long)ctx.world->tick);
        }

        ImGui::SameLine(0.0f, 20.0f);
        const bool playing = ctx.replayActive && ctx.player
                           ? ctx.player->isPlaying() : !ctx.world->paused;
        if (ImGui::SmallButton(playing ? "Pause" : "Play")) {
            if (ctx.togglePlay) ctx.togglePlay();
            else ctx.world->paused = !ctx.world->paused;
        }
        ImGui::SameLine();
        if (ImGui::SmallButton("Step")) {
            if (ctx.singleStep) ctx.singleStep();
            else { ctx.world->paused = true; ctx.world->stepOnce(); }
        }
        ImGui::SameLine();
        const bool replaying = ctx.replayActive && ctx.player != nullptr;
        if (ImGui::SmallButton("0.5x")) {
            if (replaying) ctx.player->setSpeed(ctx.player->speed() / 2.0);
            else ctx.world->timeScale = std::max(ctx.world->timeScale / 2.0, 1e-3);
        }
        ImGui::SameLine();
        ImGui::Text("%.2g x", replaying ? ctx.player->speed() : ctx.world->timeScale);
        ImGui::SameLine();
        if (ImGui::SmallButton("2x")) {
            if (replaying) ctx.player->setSpeed(ctx.player->speed() * 2.0);
            else ctx.world->timeScale = std::min(ctx.world->timeScale * 2.0, 1e7);
        }
        ImGui::SameLine();
        if (ImGui::SmallButton(ctx.input->hudVisible() ? "Hide panels (H)" : "Panels (H)"))
            ctx.input->setPanelsVisible(!ctx.input->hudVisible());
        ImGui::SameLine();
        ImGui::TextDisabled("FPS");
        ImGui::SameLine(0.0f, 6.0f);
        ImGui::Text("%.0f", ctx.fps);
    }
    ImGui::End();
}

void SadimUi::drawLeftDrawer(UiContext& ctx) {
    ImGui::SetNextWindowPos(ImVec2(10.0f, 52.0f), ImGuiCond_FirstUseEver);
    ImGui::SetNextWindowSize(ImVec2(262.0f, 505.0f), ImGuiCond_FirstUseEver);
    if (ImGui::Begin("Scene & tools", nullptr, ImGuiWindowFlags_NoCollapse | ImGuiWindowFlags_NoSavedSettings)) {
        ImGui::TextDisabled("PRESETS");
        const char* labels[4] = {"1  Solar System", "2  Binary Stars", "3  Slingshot", "4  Chaos disk"};
        for (int n = 1; n <= 4; ++n)
            if (ImGui::Button(labels[n - 1], ImVec2(-1.0f, 0.0f))) ctx.input->loadPreset(n);

        ImGui::Separator();
        if (ImGui::Button("Quick save (F5)", ImVec2(-1.0f, 0.0f))) ctx.input->quicksave();
        if (ImGui::Button("Quick load (F9)", ImVec2(-1.0f, 0.0f))) ctx.input->quickload();
        if (ImGui::Button("Reset to preset (F10)", ImVec2(-1.0f, 0.0f))) ctx.input->resetToSnapshot();

        ImGui::Separator();
        ImGui::TextDisabled("GRID");
        gs::render::GridConfig g = ctx.input->gridConfig();
        int gm = g.mode == gs::render::GridMode::Bend ? 0
               : g.mode == gs::render::GridMode::Flat ? 1 : 2;
        if (ImGui::RadioButton("Bend (illustrative)", gm == 0)) ctx.input->setGridMode(gs::render::GridMode::Bend);
        if (ImGui::RadioButton("Flat", gm == 1)) ctx.input->setGridMode(gs::render::GridMode::Flat);
        if (ImGui::RadioButton("Off", gm == 2)) ctx.input->setGridMode(gs::render::GridMode::Off);

        ImGui::Separator();
        ImGui::TextDisabled("LAUNCH VELOCITY");
        if (ImGui::Button("Circular snap (C)", ImVec2(-1.0f, 0.0f)))
            if (!ctx.input->snapVelocity(gs::SnapKind::Circular))
                pushToast("Snap needs a placing or selected light body near an attractor", true);
        if (ImGui::Button("Escape snap (E)", ImVec2(-1.0f, 0.0f)))
            if (!ctx.input->snapVelocity(gs::SnapKind::Escape))
                pushToast("Snap needs a placing or selected light body near an attractor", true);

        if (mode_ == UiMode::Lab) drawExperimentPanel(ctx);
        if (mode_ == UiMode::Validate) {
            ImGui::Separator();
            ImGui::TextDisabled("NUMERICAL AUDIT");
            bool fixed = ctx.world->fixedStepMode();
            if (ImGui::Checkbox("Fixed step (SIM_DT only)", &fixed)) ctx.world->setFixedStepMode(fixed);
            ImGui::Text("tick: %llu", static_cast<unsigned long long>(ctx.world->tick));
            ImGui::Separator();
            drawReplayPanel(ctx);
        }
    }
    ImGui::End();
}

void SadimUi::drawExperimentPanel(UiContext& ctx) {
    ImGui::Separator();
    ImGui::TextDisabled("GUIDED EXPERIMENTS");
    const gs::ExperimentId ids[3] = {gs::ExperimentId::KeplerThirdLaw,
                                     gs::ExperimentId::SlingshotDeltaV,
                                     gs::ExperimentId::ConservationAudit};
    const char* titles[3] = {"Kepler's third law", "Slingshot delta-v", "Conservation audit"};
    for (int i = 0; i < 3; ++i) {
        const std::string btn = std::string("Load setup  ") + titles[i];
        if (ImGui::Button(btn.c_str(), ImVec2(-1.0f, 0.0f)) && ctx.loadExperiment)
            ctx.loadExperiment(ids[i]);
    }
    if (!ctx.experiments || !ctx.experiments->active()) return;
    const auto& def = ctx.experiments->definition();
    const auto r = ctx.experiments->result();
    ImGui::Separator();
    ImGui::TextWrapped("%s", def.title.c_str());
    ImGui::TextWrapped("%s", def.instructions.c_str());
    ImGui::TextColored(ImVec4(theme_.annotationViolet.r, theme_.annotationViolet.g,
                              theme_.annotationViolet.b, 1.0f),
                       "%s", def.analyticRelation.c_str());

    if (def.id == gs::ExperimentId::ConservationAudit) {
        ImGui::Separator();
        ImGui::TextDisabled("AUDIT SETTINGS");
        double frac = ctx.experiments->softeningFrac();
        double floor = ctx.experiments->softeningFloor();
        double dt = ctx.experiments->auditDt();
        float fracSlider = float(frac);
        if (ImGui::SliderFloat("softening frac", &fracSlider, 0.0f, 0.5f, "%.3f")) {
            frac = fracSlider;
            if (ctx.applyAuditOptions) ctx.applyAuditOptions(frac, floor, dt);
        }
        if (ImGui::InputDouble("softening floor (m)", &floor, 0.0, 0.0, "%.4g"))
            if (ctx.applyAuditOptions) ctx.applyAuditOptions(frac, floor, dt);
        if (ImGui::SmallButton("dt 1/480 s") && ctx.applyAuditOptions)
            ctx.applyAuditOptions(frac, floor, gs::World::SIM_DT);
        ImGui::SameLine();
        if (ImGui::SmallButton("dt 1 s") && ctx.applyAuditOptions)
            ctx.applyAuditOptions(frac, floor, 1.0);
        ImGui::SameLine();
        if (ImGui::SmallButton("dt 10 s") && ctx.applyAuditOptions)
            ctx.applyAuditOptions(frac, floor, 10.0);
    }

    ImGui::Separator();
    ImGui::TextDisabled("MEASURED");
    for (const auto& [k, v] : r.measured)
        if (std::isfinite(v)) ImGui::Text("%s: %.8g", k.c_str(), v);
    ImGui::TextDisabled("EXPECTED");
    for (const auto& [k, v] : r.expected)
        if (std::isfinite(v)) ImGui::Text("%s: %.8g", k.c_str(), v);
    if (!r.verdict.empty()) {
        ImGui::Separator();
        if (r.passed) ImGui::TextColored(ImVec4(0.6f, 0.9f, 0.7f, 1.0f), "PASS");
        else ImGui::TextDisabled("IN PROGRESS");
        ImGui::TextWrapped("%s", r.verdict.c_str());
    }
    if (ImGui::Button("Export results CSV", ImVec2(-1.0f, 0.0f)) && ctx.exportExperimentCsv) {
        if (ctx.exportExperimentCsv()) pushToast("Experiment results CSV written");
        else pushToast("Could not write experiment results CSV", true);
    }
}

void SadimUi::drawReplayPanel(UiContext& ctx) {
    ImGui::TextDisabled("DETERMINISTIC REPLAY");
    const bool rec = ctx.recorder && ctx.recorder->isRecording();
    if (!rec) {
        if (ImGui::Button("Record run", ImVec2(-1.0f, 0.0f)) && ctx.startRecording) {
            if (ctx.startRecording()) pushToast("Recording started");
            else pushToast("Recording failed — see sadim.log", true);
        }
    } else if (ImGui::Button("Stop recording", ImVec2(-1.0f, 0.0f)) && ctx.stopRecording) {
        ctx.stopRecording();
        pushToast("Recording stopped");
    }
    if (ImGui::Button("Replay from saved run", ImVec2(-1.0f, 0.0f)) && ctx.startReplay) {
        if (ctx.startReplay()) pushToast("Replay loaded");
        else pushToast("No saved replay — record a run first", true);
    }
    if (ctx.player) {
        if (ImGui::SmallButton(ctx.player->isPlaying() ? "Pause replay" : "Play replay") &&
            ctx.replayTogglePlay)
            ctx.replayTogglePlay();
        ImGui::SameLine();
        if (ImGui::SmallButton("Single step") && ctx.replayStep) ctx.replayStep();

        const auto& ticks = ctx.player->checkpointTicks();
        if (!ticks.empty()) {
            checkpointIdx_ = std::clamp(checkpointIdx_, 0, int(ticks.size()) - 1);
            ImGui::SetNextItemWidth(-1.0f);
            if (ImGui::BeginCombo("##checkpoint",
                                  ("Checkpoint tick " + std::to_string(ticks[std::size_t(checkpointIdx_)])).c_str())) {
                for (int i = 0; i < int(ticks.size()); ++i) {
                    const std::string label = "tick " + std::to_string(ticks[std::size_t(i)]);
                    if (ImGui::Selectable(label.c_str(), i == checkpointIdx_)) checkpointIdx_ = i;
                }
                ImGui::EndCombo();
            }
            if (ImGui::Button("Jump to checkpoint", ImVec2(-1.0f, 0.0f)) && ctx.replayJump)
                ctx.replayJump(ticks[std::size_t(checkpointIdx_)]);
        }
        ImGui::TextDisabled("tick %llu / %llu  ·  %s",
                            (unsigned long long)ctx.world->tick,
                            (unsigned long long)ctx.player->endTick(),
                            ctx.player->isPlaying() ? "playing" : "paused");
    }
}

void SadimUi::drawRightDrawer(UiContext& ctx) {
    ImGui::SetNextWindowPos(ImVec2(ImGui::GetIO().DisplaySize.x - 310.0f, 52.0f), ImGuiCond_FirstUseEver);
    ImGui::SetNextWindowSize(ImVec2(298.0f, 380.0f), ImGuiCond_FirstUseEver);
    if (ImGui::Begin("Body & numbers", nullptr, ImGuiWindowFlags_NoCollapse | ImGuiWindowFlags_NoSavedSettings)) {
        const gs::World& w = *ctx.world;
        const std::uint64_t target = ctx.input->isPlacing() ? ctx.input->placingId()
                                                             : ctx.input->selectedId();
        if (target != 0) {
            const gs::Body* b = findBody(w, target);
            if (b) {
                ImGui::TextDisabled(ctx.input->isPlacing() ? "PLACING BODY" : "SELECTED BODY");
                ImGui::Text("mass: %.4g kg (%.3g M_sun)", b->mass, b->mass / kSolarMass);
                ImGui::Text("speed: %.3g km/s", glm::length(b->velocity) / 1000.0);
                ImGui::Text("physical radius: %s", fmtLength(b->radius()).c_str());
                ImGui::TextDisabled("Visual size floor applied; tiny bodies render as dots");

                gs::OrbitalAnalyzer analyzer;
                const auto el = analyzer.compute(w, target);
                ImGui::Separator();
                ImGui::TextDisabled("ORBITAL ELEMENTS (two-body approximation)");
                if (el.valid) {
                    ImGui::Text("a = %s", fmtLength(el.a).c_str());
                    ImGui::Text("e = %.4f", el.e);
                    ImGui::Text("i = %.3f deg", el.i * 57.295779513);
                    ImGui::Text("T = %s", el.T > 0.0 ? fmtDuration(el.T).c_str() : "unbound");
                } else {
                    ImGui::TextDisabled("No two-body orbit for this body.");
                }
                if (el.weakTwoBody) {
                    ImGui::TextColored(ImVec4(theme_.annotationViolet.r, theme_.annotationViolet.g,
                                              theme_.annotationViolet.b, 1.0f),
                                       "Two-body estimate weak: perturbation ratio %.3f",
                                       el.perturbationRatio);
                }

                if (ctx.input->isPlacing()) {
                    const auto pred = analyzer.predict(w, *b);
                    if (pred.valid) {
                        ImGui::Separator();
                        ImGui::Text("v circular: %.3g km/s", pred.vCirc / 1000.0);
                        ImGui::Text("v escape:   %.3g km/s", pred.vEscape / 1000.0);
                    } else if (!pred.invalidReason.empty()) {
                        ImGui::TextDisabled("%s", pred.invalidReason.c_str());
                    }
                }
            }
        } else {
            ImGui::TextDisabled("Click a body to inspect its orbit.");
        }

        ImGui::Separator();
        ImGui::TextDisabled("NUMERICAL MODEL");
        if (fonts_.mono) ImGui::PushFont(fonts_.mono);
        ImGui::Text("solver: %s", w.bodies.size() > 64 ? "Barnes-Hut (θ = 0.5)" : "direct O(n²)");
        ImGui::TextDisabled("Switches to Barnes-Hut above 64 bodies");
        ImGui::Text("softening: %.2f · (R1 + R2)", w.config.softeningFrac);
        ImGui::Text("floor: %.3g km", w.config.softeningFloor / 1000.0);
        ImGui::Text("dt: 1/480 s  ·  trails: %d", ctx.input->trailCap());
        if (fonts_.mono) ImGui::PopFont();
    }
    ImGui::End();
}

void SadimUi::drawBottomDock(UiContext& ctx) {
    ImGuiIO& io = ImGui::GetIO();
    ImGui::SetNextWindowPos(ImVec2(0.0f, io.DisplaySize.y - 250.0f), ImGuiCond_Always);
    ImGui::SetNextWindowSize(ImVec2(io.DisplaySize.x, 250.0f), ImGuiCond_Always);
    if (ImGui::Begin("Diagnostics", nullptr, ImGuiWindowFlags_NoSavedSettings | ImGuiWindowFlags_NoCollapse)) {
        if (ctx.input->gridConfig().mode == gs::render::GridMode::Bend) {
            ImGui::TextColored(ImVec4(theme_.annotationViolet.r, theme_.annotationViolet.g,
                                      theme_.annotationViolet.b, 1.0f),
                               "Illustrative potential well, depth exaggerated, not general relativity");
        } else {
            ImGui::TextDisabled("Grid flat / off. Tiny bodies render as dots until you zoom in.");
        }
        gs::CsvMetadata meta;
        meta.G = gs::G;
        meta.dt = gs::World::SIM_DT;
        meta.softeningFrac = ctx.world->config.softeningFrac;
        meta.softeningFloor = ctx.world->config.softeningFloor;
        meta.solver = ctx.world->bodies.size() > 64 ? "barnes-hut" : "direct";
        meta.theta = 0.5;
        meta.scenario = ctx.input->sceneName();
        const std::vector<gs::ChartSeries> experimentSeries =
            (ctx.experiments && ctx.experiments->active()) ? ctx.experiments->chartData()
                                                          : std::vector<gs::ChartSeries>{};
        if (plots_.draw(*ctx.diag, meta, *ctx.world,
                        experimentSeries.empty() ? nullptr : &experimentSeries)) {
            const fs::path path = gs::core::Paths::dataDir() / "diagnostics.csv";
            if (ctx.diag->writeCsv(path, meta))
                pushToast("CSV written to " + path.string(), false);
            else
                pushToast("CSV export failed: cannot write " + path.string(), true);
        }
    }
    ImGui::End();
}

void SadimUi::drawRibbon(UiContext& ctx) {
    ImGuiIO& io = ImGui::GetIO();
    const ImVec2 size(560.0f, 0.0f);
    ImGui::SetNextWindowPos(ImVec2(io.DisplaySize.x * 0.5f - size.x * 0.5f, 54.0f), ImGuiCond_FirstUseEver);
    ImGui::SetNextWindowSize(size, ImGuiCond_FirstUseEver);
    ImGui::SetNextWindowBgAlpha(theme_.panelAlpha);
    const bool wasOpen = ribbonOpen_;
    if (ImGui::Begin("Getting started", &ribbonOpen_, ImGuiWindowFlags_NoCollapse)) {
        ImGui::Text("1. Click empty space to drop a body (hold left mouse to place, release to drop).");
        ImGui::Text("2. Hold right mouse to grow mass, scroll to push or pull, C for a circular orbit.");
        ImGui::Text("3. Use the time controls above, or P to pause and . to single-step.");
        ImGui::Separator();
        if (ImGui::Button("Pause / Play (P)")) {
            if (ctx.togglePlay) ctx.togglePlay();
            else ctx.world->paused = !ctx.world->paused;
        }
        ImGui::SameLine();
        if (ImGui::Button("Step (.)")) {
            if (ctx.singleStep) ctx.singleStep();
            else { ctx.world->paused = true; ctx.world->stepOnce(); }
        }
        ImGui::SameLine();
        if (ImGui::Button("Got it — hide")) ribbonOpen_ = false;
    }
    ImGui::End();
    if (wasOpen && !ribbonOpen_) savePrefs();
}

void SadimUi::drawKeyReference(UiContext& ctx) {
    if (ImGui::Begin("Keys (F1 to close)")) {
        // Keys stay dim, actions stay bright, so the list scans at a glance.
        auto keyRow = [](const char* key, const char* action) {
            ImGui::TextDisabled("%s", key);
            ImGui::SameLine(190.0f);
            ImGui::TextUnformatted(action);
        };
        keyRow("WASD + Space / Shift", "fly camera");
        keyRow("Right-drag or middle-drag", "look around");
        keyRow("Left-click body", "select; drag to grab and fling");
        keyRow("Left-click space", "drop a new body; scroll pushes/pulls");
        keyRow("C / E", "circular / escape velocity snap");
        keyRow("F / Delete", "follow or remove the selected body");
        keyRow("H", "hide / show panels");
        keyRow("1-4", "load preset");
        keyRow("F5 / F9 / F10", "quicksave / quickload / reset");
        keyRow("P / .", "pause / single-step");
        keyRow("= / - / 0", "time scale up / down / real time");
        keyRow("[ / ] / Q", "trail length / quit");
    }
    ImGui::End();
    (void)ctx;
}

void SadimUi::drawToasts() {
    ImGuiIO& io = ImGui::GetIO();
    float y = 50.0f;
    for (auto it = toasts_.begin(); it != toasts_.end();) {
        if (it->expiresAt < clock_) { it = toasts_.erase(it); continue; }
        ImGui::SetNextWindowPos(ImVec2(io.DisplaySize.x * 0.5f - 220.0f, y), ImGuiCond_Always);
        ImGui::SetNextWindowBgAlpha(theme_.panelAlpha);
        const ImGuiWindowFlags flags = ImGuiWindowFlags_NoTitleBar | ImGuiWindowFlags_NoResize |
                                       ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoSavedSettings |
                                       ImGuiWindowFlags_AlwaysAutoResize;
        const std::string id = "##toast" + std::to_string(it - toasts_.begin());
        if (ImGui::Begin(id.c_str(), nullptr, flags)) {
            if (it->error) ImGui::TextColored(ImVec4(1.0f, 0.45f, 0.4f, 1.0f), "%s", it->text.c_str());
            else ImGui::TextUnformatted(it->text.c_str());
        }
        ImGui::End();
        y += 36.0f;
        ++it;
    }
}

} // namespace gs::ui
