#include "ui/plots.hpp"
#include "physics/constants.hpp"
#include "physics/diagnostics.hpp"
#include "physics/experiment.hpp"
#include "physics/orbital_elements.hpp"
#include "physics/world.hpp"
#include <implot.h>
#include <imgui.h>
#include <cmath>
#include <vector>

namespace gs::ui {

namespace {
constexpr double kAu = 1.495978707e11;
constexpr double kYear = 365.25 * 86400.0;
constexpr double kPi = 3.14159265358979323846;
}

bool DiagnosticsPlots::draw(const gs::Diagnostics& diag, const gs::CsvMetadata& meta,
                            const gs::World& world,
                            const std::vector<gs::ChartSeries>* experimentSeries) {
    bool exportCsv = false;

    std::vector<double> t, de, dl, sep, speed;
    t.reserve(diag.history.size());
    de.reserve(diag.history.size());
    dl.reserve(diag.history.size());
    sep.reserve(diag.history.size());
    speed.reserve(diag.history.size());
    double curDe = 0.0, curDl = 0.0;
    for (const auto& s : diag.history) {
        t.push_back(s.t);
        de.push_back(s.dE_rel);
        dl.push_back(s.dL_rel);
        sep.push_back(s.sep / 1000.0);     // km
        speed.push_back(s.speed / 1000.0); // km/s
        curDe = s.dE_rel;
        curDl = s.dL_rel;
    }

    if (ImGui::BeginTable("diag_header", 5, ImGuiTableFlags_SizingStretchProp)) {
        ImGui::TableNextRow();
        ImGui::TableSetColumnIndex(0);
        ImGui::TextDisabled("Solver");
        ImGui::SameLine();
        ImGui::Text("%s (θ=%.2g)", meta.solver.c_str(), meta.theta);
        ImGui::TableSetColumnIndex(1);
        ImGui::TextDisabled("bodies");
        ImGui::SameLine();
        ImGui::Text("%d", int(world.bodies.size()));
        ImGui::TableSetColumnIndex(2);
        ImGui::TextDisabled("dE now / max");
        ImGui::SameLine();
        ImGui::Text("%.2e / %.2e", curDe, diag.maxAbsDRel());
        ImGui::TableSetColumnIndex(3);
        ImGui::TextDisabled("dL now / max");
        ImGui::SameLine();
        ImGui::Text("%.2e / %.2e", curDl, diag.maxAbsLRel());
        ImGui::TableSetColumnIndex(4);
        ImGui::TextDisabled("audit");
        ImGui::SameLine();
        ImGui::TextUnformatted(diag.auditValid() ? "valid" : "invalid");
        ImGui::EndTable();
    }

    ImGui::Checkbox("Log scale for drift", &symLog_);
    ImGui::SameLine();
    if (ImGui::Button("Export CSV")) exportCsv = true;

    if (ImGui::BeginTabBar("diag_tabs")) {
        if (ImGui::BeginTabItem("Energy & L")) {
            if (ImPlot::BeginPlot("Energy and angular momentum drift", ImVec2(-1, -1))) {
                ImPlot::SetupAxes("simulation time (s)", "relative drift", 0, 0);
                ImPlot::SetupAxisScale(ImAxis_Y1,
                    symLog_ ? ImPlotScale_SymLog : ImPlotScale_Linear);
                ImPlot::PlotLine("dE / E0", t.data(), de.data(), int(t.size()));
                ImPlot::PlotLine("dL / L0", t.data(), dl.data(), int(t.size()));
                ImPlot::EndPlot();
            }
            ImGui::EndTabItem();
        }
        if (ImGui::BeginTabItem("Separation")) {
            if (ImPlot::BeginPlot("Separation to primary", ImVec2(-1, -1))) {
                ImPlot::SetupAxes("simulation time (s)", "distance (km)", 0, 0);
                ImPlot::PlotLine("separation", t.data(), sep.data(), int(t.size()));
                ImPlot::EndPlot();
            }
            ImGui::EndTabItem();
        }
        if (ImGui::BeginTabItem("Speed")) {
            if (ImPlot::BeginPlot("Speed relative to primary", ImVec2(-1, -1))) {
                ImPlot::SetupAxes("simulation time (s)", "speed (km/s)", 0, 0);
                ImPlot::PlotLine("speed", t.data(), speed.data(), int(t.size()));
                ImPlot::EndPlot();
            }
            ImGui::EndTabItem();
        }
        if (ImGui::BeginTabItem("Kepler T² vs a³")) {
            std::vector<double> x, y;
            double totalMass = 0.0;
            for (const auto& b : world.bodies)
                if (!b.ghost) totalMass += b.mass;
            OrbitalAnalyzer analyzer;
            for (const auto& b : world.bodies) {
                if (b.ghost) continue;
                const auto el = analyzer.compute(world, b.id);
                if (el.valid && el.T > 0.0 && el.a > 0.0) {
                    x.push_back(std::pow(el.a / kAu, 3));
                    y.push_back(std::pow(el.T / kYear, 2));
                }
            }
            const double slope = (totalMass > 0.0)
                ? (4.0 * kPi * kPi / (gs::G * totalMass)) * std::pow(kAu, 3) / std::pow(kYear, 2)
                : 0.0;
            ImGui::Text("Expected slope 4π²/(G M_total) = %.4g yr² / AU³ (instantaneous a, T)", slope);
            if (ImPlot::BeginPlot("Kepler's third law scatter", ImVec2(-1, -1))) {
                ImPlot::SetupAxes("a³ (AU³)", "T² (yr²)", 0, 0);
                if (!x.empty()) ImPlot::PlotScatter("bodies (instantaneous)", x.data(), y.data(), int(x.size()));
                ImPlot::EndPlot();
            }
            ImGui::EndTabItem();
        }
        if (experimentSeries && !experimentSeries->empty()) {
            if (ImGui::BeginTabItem("Experiment")) {
                const std::string& title = experimentSeries->front().title;
                if (ImPlot::BeginPlot(title.c_str(), ImVec2(-1, -1))) {
                    ImPlot::SetupAxes(experimentSeries->front().xLabel.c_str(),
                                      experimentSeries->front().yLabel.c_str(), 0, 0);
                    for (const auto& s : *experimentSeries) {
                        if (s.x.size() != s.y.size() || s.x.empty()) continue;
                        ImPlot::PlotLine(s.title.c_str(), s.x.data(), s.y.data(), int(s.x.size()));
                    }
                    ImPlot::EndPlot();
                }
                ImGui::EndTabItem();
            }
        }
        ImGui::EndTabBar();
    }

    return exportCsv;
}

} // namespace gs::ui
