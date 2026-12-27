#pragma once

namespace gs {
class Diagnostics;
class World;
struct CsvMetadata;
}

namespace gs::ui {

// Live ImPlot diagnostic strip. Reads a Diagnostics timeline and never mutates
// simulation state. Returns true when the user clicks Export CSV.
class DiagnosticsPlots {
public:
    bool draw(const gs::Diagnostics& diag, const gs::CsvMetadata& meta, const gs::World& world);

private:
    bool symLog_ = true;
};

} // namespace gs::ui
