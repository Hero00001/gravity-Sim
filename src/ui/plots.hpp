#pragma once

#include <vector>

namespace gs {
class Diagnostics;
class World;
struct CsvMetadata;
struct ChartSeries;
}

namespace gs::ui {

// Live ImPlot diagnostic strip. Reads a Diagnostics timeline and never mutates
// simulation state. Returns true when the user clicks Export CSV.
class DiagnosticsPlots {
public:
    bool draw(const gs::Diagnostics& diag, const gs::CsvMetadata& meta, const gs::World& world,
              const std::vector<gs::ChartSeries>* experimentSeries = nullptr);

private:
    bool symLog_ = true;
};

} // namespace gs::ui
