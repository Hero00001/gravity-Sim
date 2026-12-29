#include "physics/experiment.hpp"
#include "physics/constants.hpp"
#include <algorithm>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <locale>
#include <sstream>

namespace gs {

namespace {
constexpr double kPi = 3.14159265358979323846;
const double kKeplerMass = 1.989e30;
const double kTestMass = 1.0e20;

double getState(const ExperimentContext& c, const std::string& key, double fallback = 0.0) {
    const auto it = c.state.find(key);
    return (it == c.state.end()) ? fallback : it->second;
}

std::string num(double v) {
    if (!std::isfinite(v)) return {};
    std::ostringstream os;
    os.imbue(std::locale::classic());
    os << std::setprecision(17) << v;
    return os.str();
}

const Body* findBody(const World& w, std::uint64_t id) {
    for (const auto& b : w.bodies)
        if (b.id == id) return &b;
    return nullptr;
}

std::uint64_t heaviest(const World& w) {
    std::uint64_t id = 0;
    double best = -1.0;
    for (const auto& b : w.bodies)
        if (!b.ghost && b.mass > best) { best = b.mass; id = b.id; }
    return id;
}

double wrapAngle(double a) {
    while (a > kPi) a -= 2.0 * kPi;
    while (a <= -kPi) a += 2.0 * kPi;
    return a;
}

struct OlsFit {
    double slope = 0.0;
    double intercept = 0.0;
    double r2 = 0.0;
};

OlsFit ordinaryLeastSquares(const std::vector<ExperimentSample>& points) {
    OlsFit fit;
    if (points.size() < 2) return fit;
    const std::size_t n = points.size();
    double sx = 0.0, sy = 0.0;
    for (const auto& p : points) { sx += p.x; sy += p.y; }
    const double mx = sx / double(n), my = sy / double(n);
    double sxx = 0.0, sxy = 0.0;
    for (const auto& p : points) {
        const double dx = p.x - mx, dy = p.y - my;
        sxx += dx * dx;
        sxy += dx * dy;
    }
    if (sxx <= 0.0) return fit;
    fit.slope = sxy / sxx;
    fit.intercept = my - fit.slope * mx;
    double ssRes = 0.0, ssTot = 0.0;
    for (const auto& p : points) {
        const double pred = fit.slope * p.x + fit.intercept;
        ssRes += (p.y - pred) * (p.y - pred);
        ssTot += (p.y - my) * (p.y - my);
    }
    fit.r2 = (ssTot > 0.0) ? (1.0 - ssRes / ssTot) : 0.0;
    return fit;
}

Scene flatScene(const std::string& name, double timeScale, double refRadius) {
    Scene s;
    s.name = name;
    s.timeScale = timeScale;
    s.grid = {SceneGridMode::Flat, 200000.0, 30};
    s.refRadiusUnits = refRadius;
    return s;
}
} // namespace

ExperimentDefinition makeKeplerThirdLaw() {
    ExperimentDefinition d;
    d.id = ExperimentId::KeplerThirdLaw;
    d.title = "Kepler's third law";
    d.instructions =
        "Four light test bodies orbit a 1 solar mass star on circular paths at 1, 2, 3.5 and "
        "5e11 m. Let each body complete one full revolution, then compare the fitted T^2 versus "
        "a^3 slope with 4*pi^2/[G(M+m)].";
    d.analyticRelation =
        "T^2 = [4*pi^2 / (G (M + m))] * a^3 + intercept; expected slope for M = 1.989e30 kg, "
        "m = 1e20 kg.";
    d.columns = {
        {"body_id", "body", ""},
        {"a_m", "semi-major axis a", "m"},
        {"T_s", "measured period T", "s"},
        {"a3", "a^3", "m^3"},
        {"T2", "T^2", "s^2"}
    };
    d.chartTitle = "Kepler fit: T^2 vs a^3";
    d.chartXLabel = "a^3 (m^3)";
    d.chartYLabel = "T^2 (s^2)";

    d.makeSetup = [] {
        Scene s = flatScene("Kepler's third law", 1e5, 450000.0);
        Body sun;
        sun.mass = kKeplerMass;
        sun.density = 1408.0;
        sun.color = {1.0f, 0.88f, 0.42f, 1.0f};
        sun.glow = true;
        s.bodies.push_back(sun);

        const double radii[4] = {1.0e11, 2.0e11, 3.5e11, 5.0e11};
        const glm::vec4 colors[4] = {
            {0.50f, 0.72f, 1.00f, 1.0f}, {0.62f, 0.88f, 0.74f, 1.0f},
            {0.92f, 0.72f, 0.52f, 1.0f}, {0.80f, 0.66f, 0.96f, 1.0f}
        };
        for (int i = 0; i < 4; ++i) {
            Body b;
            b.mass = kTestMass;
            b.density = 3344.0;
            b.color = colors[i];
            b.position = {radii[i], 0.0, 0.0};
            b.velocity = {0.0, 0.0, std::sqrt(G * kKeplerMass / radii[i])};
            s.bodies.push_back(b);
        }
        return s;
    };

    d.onStep = [](ExperimentContext& c) {
        if (!c.world || !c.analyzer) return;
        const World& w = *c.world;
        const std::uint64_t primaryId = heaviest(w);
        const Body* primary = findBody(w, primaryId);
        if (!primary) return;
        for (const auto& b : w.bodies) {
            if (b.ghost || b.id == primaryId) continue;
            const std::string angKey = "ang_" + std::to_string(b.id);
            const std::string sweepKey = "sweep_" + std::to_string(b.id);
            const std::string startKey = "start_" + std::to_string(b.id);
            const std::string doneKey = "done_" + std::to_string(b.id);
            const double theta = std::atan2(b.position.z - primary->position.z,
                                            b.position.x - primary->position.x);
            if (!c.state.count(angKey)) {
                c.state[angKey] = theta;
                c.state[sweepKey] = 0.0;
                c.state[startKey] = w.simTime;
                c.state[doneKey] = 0.0;
                continue;
            }
            const double delta = wrapAngle(theta - c.state[angKey]);
            c.state[angKey] = theta;
            double sweep = c.state[sweepKey] + delta;
            if (getState(c, doneKey) >= 1.0) {
                c.state[sweepKey] = std::fmod(sweep, 2.0 * kPi);
                continue;
            }
            if (sweep >= 2.0 * kPi) {
                const double period = w.simTime - c.state[startKey];
                const OrbitalElements el = c.analyzer->compute(w, b.id, primaryId);
                if (el.valid && el.a > 0.0 && period > 0.0) {
                    ExperimentRow row;
                    row.bodyId = b.id;
                    row.values["body_id"] = double(b.id);
                    row.values["a_m"] = el.a;
                    row.values["T_s"] = period;
                    row.values["a3"] = el.a * el.a * el.a;
                    row.values["T2"] = period * period;
                    c.rows.push_back(row);
                    ExperimentSample pt;
                    pt.t = period;
                    pt.x = row.values["a3"];
                    pt.y = row.values["T2"];
                    pt.bodyId = b.id;
                    c.samples.push_back(pt);
                    c.state[doneKey] = 1.0;
                    c.state[sweepKey] = 0.0;
                }
            } else {
                c.state[sweepKey] = sweep;
            }
        }
    };

    d.evaluate = [](const ExperimentContext& c) {
        ExperimentResult r;
        const OlsFit fit = ordinaryLeastSquares(c.samples);
        const double expectedSlope = 4.0 * kPi * kPi / (G * (kKeplerMass + kTestMass));
        r.measured["slope"] = fit.slope;
        r.measured["intercept"] = fit.intercept;
        r.measured["r2"] = fit.r2;
        r.measured["completed_periods"] = double(c.samples.size());
        r.expected["slope"] = expectedSlope;
        const double relErr = std::fabs(fit.slope - expectedSlope) / expectedSlope;
        r.measured["slope_rel_error"] = relErr;
        r.passed = (c.samples.size() >= 4) && (relErr <= 0.01) && (fit.r2 > 0.999);
        char buf[512];
        std::snprintf(buf, sizeof(buf),
                      "%d of 4 periods measured; slope %.6g vs expected %.6g (%.3f%% error), "
                      "R^2 = %.8f. %s",
                      int(c.samples.size()), fit.slope, expectedSlope, relErr * 100.0, fit.r2,
                      r.passed ? "Pass: Kepler's third law holds within 1%." :
                                 "Collect one full period for all four bodies to finish the fit.");
        r.verdict = buf;
        return r;
    };
    return d;
}

ExperimentDefinition makeSlingshotDeltaV() {
    ExperimentDefinition d;
    d.id = ExperimentId::SlingshotDeltaV;
    d.title = "Slingshot delta-v";
    d.instructions =
        "A probe flies past a Jupiter-mass planet on a circular orbit around a solar-mass star. "
        "Watch the planet-relative speed and direction before and after the flyby, and compare "
        "the deflection with the ideal hyperbolic prediction.";
    d.analyticRelation =
        "tan(delta / 2) = mu_p / (b * v_inf^2), with mu_p = G m_p; finite Plummer softening "
        "and solar tides shift the measured angle slightly.";
    d.columns = {
        {"v_inf_ms", "asymptotic speed", "m/s"},
        {"impact_parameter_m", "impact parameter b", "m"},
        {"delta_v_ms", "planet-relative delta-v", "m/s"},
        {"deflection_rad", "deflection angle", "rad"},
        {"heliocentric_speed_before_ms", "heliocentric speed before", "m/s"},
        {"heliocentric_speed_after_ms", "heliocentric speed after", "m/s"}
    };
    d.chartTitle = "Flyby separation";
    d.chartXLabel = "time (s)";
    d.chartYLabel = "probe-planet separation (m)";

    d.makeSetup = [] {
        Scene s = flatScene("Slingshot delta-v", 1e4, 250000.0);
        Body star;
        star.mass = kKeplerMass;
        star.density = 1408.0;
        star.color = {1.0f, 0.88f, 0.42f, 1.0f};
        star.glow = true;
        s.bodies.push_back(star);

        const double R = 3.0e11;
        const double mPlanet = 1.898e27;
        Body planet;
        planet.mass = mPlanet;
        planet.density = 1326.0;
        planet.color = {0.82f, 0.70f, 0.50f, 1.0f};
        planet.position = {R, 0.0, 0.0};
        planet.velocity = {0.0, 0.0, std::sqrt(G * kKeplerMass / R)};
        s.bodies.push_back(planet);

        const double vInf = 15000.0;
        const double b = 1.5e10;
        Body probe;
        probe.mass = 1000.0;
        probe.density = 1000.0;
        probe.color = {0.70f, 0.85f, 1.00f, 1.0f};
        probe.position = planet.position + glm::dvec3(8.0e10, 0.0, b);
        probe.velocity = planet.velocity + glm::dvec3(-vInf, 0.0, 0.0);
        s.bodies.push_back(probe);
        return s;
    };

    d.onStep = [](ExperimentContext& c) {
        if (!c.world) return;
        const World& w = *c.world;
        if (w.simTime <= 0.0 || w.bodies.size() < 3) return;
        const std::uint64_t starId = heaviest(w);
        std::uint64_t planetId = 0, probeId = 0;
        for (const auto& b : w.bodies) {
            if (b.ghost || b.id == starId) continue;
            if (b.mass > 1.0e24) planetId = b.id;
            else probeId = b.id;
        }
        const Body* planet = findBody(w, planetId);
        const Body* probe = findBody(w, probeId);
        if (!planet || !probe) return;

        const glm::dvec3 r = probe->position - planet->position;
        const glm::dvec3 u = probe->velocity - planet->velocity;
        const double sep = glm::length(r);
        const double speed = glm::length(u);
        const double radial = (speed > 0.0) ? glm::dot(r, u) / speed : 0.0;
        c.samples.push_back({w.simTime, sep, speed, probe->id});

        constexpr double kWindow = 3.0e10;   // well outside the planet's softening length
        if (speed <= 0.0) return;
        if (!c.state.count("entered") && sep <= kWindow && radial < 0.0) {
            const double b = glm::length(glm::cross(r, u)) / speed;
            c.state["entered"] = 1.0;
            c.state["v_inf"] = speed;
            c.state["b"] = b;
            c.state["vin_x"] = u.x; c.state["vin_y"] = u.y; c.state["vin_z"] = u.z;
            c.state["helio_in"] = glm::length(probe->velocity);
            c.state["mu_p"] = G * planet->mass;
            c.state["eps"] = pairSoftening(*planet, *probe, w.config);
            c.state["t_in"] = w.simTime;
        } else if (c.state.count("entered") && !c.state.count("exited") &&
                   sep >= kWindow && radial > 0.0) {
            const glm::dvec3 vin(getState(c, "vin_x"), getState(c, "vin_y"), getState(c, "vin_z"));
            const glm::dvec3 vout = u;
            const double magIn = glm::length(vin), magOut = glm::length(vout);
            if (magIn <= 0.0 || magOut <= 0.0) return;
            const double cosD = std::clamp(glm::dot(vin, vout) / (magIn * magOut), -1.0, 1.0);
            const double delta = std::acos(cosD);
            const double b = getState(c, "b"), vInf = getState(c, "v_inf");
            const double muP = getState(c, "mu_p");
            const double expectedDelta = (b > 0.0 && vInf > 0.0)
                ? 2.0 * std::atan(muP / (b * vInf * vInf)) : 0.0;
            const double helioOut = glm::length(probe->velocity);
            const double dv = glm::length(vout - vin);

            ExperimentRow row;
            row.bodyId = probe->id;
            row.values["v_inf_ms"] = vInf;
            row.values["impact_parameter_m"] = b;
            row.values["delta_v_ms"] = dv;
            row.values["deflection_rad"] = delta;
            row.values["heliocentric_speed_before_ms"] = getState(c, "helio_in");
            row.values["heliocentric_speed_after_ms"] = helioOut;
            row.values["heliocentric_delta_v_ms"] =
                std::fabs(helioOut - getState(c, "helio_in"));
            c.rows.clear();
            c.rows.push_back(row);
            c.expected["deflection_rad"] = expectedDelta;
            c.measured["v_inf_ms"] = vInf;
            c.measured["impact_parameter_m"] = b;
            c.measured["delta_v_ms"] = dv;
            c.measured["deflection_rad"] = delta;
            c.measured["heliocentric_speed_before_ms"] = getState(c, "helio_in");
            c.measured["heliocentric_speed_after_ms"] = helioOut;
            c.measured["heliocentric_delta_v_ms"] = row.values["heliocentric_delta_v_ms"];
            c.measured["deflection_rel_error"] = (expectedDelta > 0.0)
                ? std::fabs(delta - expectedDelta) / expectedDelta : 0.0;
            c.state["exited"] = 1.0;
            c.state["t_out"] = w.simTime;
            c.completed = true;
        }
    };

    d.evaluate = [](const ExperimentContext& c) {
        ExperimentResult r;
        for (const auto& [k, v] : c.measured) r.measured[k] = v;
        for (const auto& [k, v] : c.expected) r.expected[k] = v;
        const double eps = getState(c, "eps");
        const double relErr = getState(c, "deflection_rel_error");
        r.passed = c.completed && std::isfinite(relErr) && relErr <= 0.25;
        if (!c.completed) {
            r.verdict = "Waiting for the probe to enter and leave the encounter window.";
        } else {
            char buf[512];
            std::snprintf(buf, sizeof(buf),
                          "Measured deflection %.4f deg vs ideal %.4f deg (%.1f%% difference); "
                          "planet-relative delta-v %.3g m/s. Finite Plummer softening (eps = "
                          "%.3g m) and solar tides across the encounter shift the flyby from the "
                          "ideal point-mass hyperbola.",
                          r.measured["deflection_rad"] * 180.0 / kPi,
                          r.expected["deflection_rad"] * 180.0 / kPi, relErr * 100.0,
                          r.measured["delta_v_ms"], eps);
            r.verdict = buf;
        }
        return r;
    };
    return d;
}

ExperimentDefinition makeConservationAudit() {
    ExperimentDefinition d;
    d.id = ExperimentId::ConservationAudit;
    d.title = "Conservation audit";
    d.instructions =
        "A bound two-body orbit with Plummer softening. Change the softening or the integrator "
        "step size and watch how relative energy and angular momentum drift grow over time.";
    d.analyticRelation =
        "Leapfrog KDK is symplectic: at dt = 1/480 s relative drift stays near machine "
        "precision; coarser steps introduce bounded oscillations.";
    d.columns = {
        {"t_s", "simulation time", "s"},
        {"dE_rel", "relative energy drift", ""},
        {"dL_rel", "relative angular momentum drift", ""}
    };
    d.chartTitle = "Conservation drift";
    d.chartXLabel = "time (s)";
    d.chartYLabel = "relative drift";

    d.makeSetup = [] {
        Scene s = flatScene("Conservation audit", 1.0, 8000.0);
        const double m1 = 5.9e24, m2 = 1.0e20, r = 1.0e7;
        const double mtot = m1 + m2;
        Body a;
        a.mass = m1;
        a.position = {-r * m2 / mtot, 0.0, 0.0};
        a.color = {1.0f, 0.88f, 0.42f, 1.0f};
        a.glow = true;
        Body b;
        b.mass = m2;
        b.position = {r * m1 / mtot, 0.0, 0.0};
        b.color = {0.55f, 0.75f, 1.00f, 1.0f};
        const double eps = std::max(0.1 * (a.radius() + b.radius()), 5.0e4);
        const double vrel = std::sqrt(G * mtot * r * r / std::pow(r * r + eps * eps, 1.5));
        a.velocity = {0.0, 0.0, -vrel * m2 / mtot};
        b.velocity = {0.0, 0.0, vrel * m1 / mtot};
        s.bodies.push_back(a);
        s.bodies.push_back(b);
        return s;
    };

    d.onStep = [](ExperimentContext& c) {
        if (!c.diag || c.diag->history.empty()) return;
        const DiagnosticSample& s = c.diag->history.back();
        if (s.t <= 0.0 && !c.state.count("started")) {
            c.state["started"] = 1.0;   // baseline sample at load is not a step
            return;
        }
        c.samples.push_back({s.t, s.dE_rel, s.dL_rel, 0});
        const double maxE = std::max(getState(c, "max_dE"), std::fabs(s.dE_rel));
        const double maxL = std::max(getState(c, "max_dL"), std::fabs(s.dL_rel));
        c.state["max_dE"] = maxE;
        c.state["max_dL"] = maxL;
        c.state["steps"] = getState(c, "steps") + 1.0;
        c.completed = true;
    };

    d.evaluate = [](const ExperimentContext& c) {
        ExperimentResult r;
        const double maxE = getState(c, "max_dE");
        const double maxL = getState(c, "max_dL");
        const double limit = (c.dt > World::SIM_DT * 1.5) ? 1.0e-3 : 1.0e-6;
        r.measured["dE_rel_max"] = maxE;
        r.measured["dL_rel_max"] = maxL;
        r.measured["steps"] = getState(c, "steps");
        r.measured["dt_s"] = c.dt;
        r.measured["softening_frac"] = c.softeningFrac;
        r.measured["softening_floor"] = c.softeningFloor;
        r.expected["dE_rel_max"] = limit;
        r.passed = c.completed && c.diag && c.diag->auditValid() &&
                   std::isfinite(maxE) && maxE <= limit;
        char buf[512];
        std::snprintf(buf, sizeof(buf),
                      "dt = %.6g s, softening %.3g / %.3g m: max |dE/E0| = %.3e "
                      "(limit %.1e), max |dL/L0| = %.3e over %llu steps. %s",
                      c.dt, c.softeningFrac, c.softeningFloor, maxE, limit, maxL,
                      (unsigned long long)getState(c, "steps"),
                      r.passed ? "Pass: energy drift within bound." :
                                 "Increase dt or softening to see the numerical error change.");
        r.verdict = buf;
        return r;
    };
    return d;
}

ExperimentDefinition makeExperiment(ExperimentId id) {
    switch (id) {
        case ExperimentId::KeplerThirdLaw:   return makeKeplerThirdLaw();
        case ExperimentId::SlingshotDeltaV:  return makeSlingshotDeltaV();
        case ExperimentId::ConservationAudit: return makeConservationAudit();
    }
    return makeKeplerThirdLaw();
}

void ExperimentRunner::load(ExperimentDefinition def) {
    def_ = std::move(def);
    hasDef_ = true;
    ctx_ = ExperimentContext{};
    ctx_.world = world_;
    ctx_.diag = diag_;
    ctx_.analyzer = &analyzer_;
    ctx_.dt = World::SIM_DT;
    ctx_.softeningFrac = world_->config.softeningFrac;
    ctx_.softeningFloor = world_->config.softeningFloor;
    result_ = ExperimentResult{};

    const Scene setup = def_.makeSetup();
    refRadiusUnits_ = setup.refRadiusUnits;
    world_->config.softeningFrac = ctx_.softeningFrac;
    world_->config.softeningFloor = ctx_.softeningFloor;
    applySceneToWorld(*world_, setup);   // resets world, bodies, tick and clock
    world_->timeScale = setup.timeScale;
    diag_->begin(*world_, 0, diag_->config());
    onStep();
    result_ = def_.evaluate(ctx_);
}

void ExperimentRunner::onStep() {
    if (!hasDef_ || !def_.onStep) return;
    def_.onStep(ctx_);
    if (def_.evaluate) result_ = def_.evaluate(ctx_);
}

void ExperimentRunner::setAuditOptions(double softeningFrac, double softeningFloor, double dt) {
    ctx_.softeningFrac = std::max(0.0, softeningFrac);
    ctx_.softeningFloor = std::max(0.0, softeningFloor);
    ctx_.dt = std::max(World::SIM_DT, dt);
    world_->config.softeningFrac = ctx_.softeningFrac;
    world_->config.softeningFloor = ctx_.softeningFloor;
    world_->timeScale = ctx_.dt / World::SIM_DT;
    diag_->begin(*world_, 0, diag_->config());
    if (def_.id == ExperimentId::ConservationAudit) {
        ctx_.samples.clear();
        ctx_.rows.clear();
        ctx_.state.clear();
        ctx_.measured.clear();
        ctx_.expected.clear();
        ctx_.completed = false;
        onStep();
    }
}

bool ExperimentRunner::writeCsv(const std::filesystem::path& file) const {
    if (!hasDef_) return false;
    std::ofstream out(file, std::ios::out | std::ios::binary | std::ios::trunc);
    if (!out) return false;
    out.imbue(std::locale::classic());
    out << std::setprecision(17);
    out << "# experiment " << def_.title << "\n";
    out << "# analytic_relation " << def_.analyticRelation << "\n";
    out << "# G " << G << "\n";
    out << "# dt " << ctx_.dt << "\n";
    out << "# solver " << (world_->bodies.size() > 64 ? "barnes-hut" : "direct") << "\n";
    out << "# theta 0.5\n";
    out << "# softening_frac " << ctx_.softeningFrac << "\n";
    out << "# softening_floor " << ctx_.softeningFloor << "\n";
    out << "# scenario " << def_.title << "\n";
    for (const auto& [k, v] : result_.measured)
        if (std::isfinite(v)) out << "# measured " << k << " " << v << "\n";
    for (const auto& [k, v] : result_.expected)
        if (std::isfinite(v)) out << "# expected " << k << " " << v << "\n";
    std::string header;
    for (std::size_t i = 0; i < def_.columns.size(); ++i) {
        if (i) header += ',';
        header += def_.columns[i].key;
    }
    out << "# column_names " << header << "\n";
    out << header << "\n";
    for (const auto& row : ctx_.rows) {
        for (std::size_t i = 0; i < def_.columns.size(); ++i) {
            if (i) out << ',';
            const auto it = row.values.find(def_.columns[i].key);
            if (it != row.values.end()) out << num(it->second);
        }
        out << '\n';
    }
    return out.good();
}

std::vector<ChartSeries> ExperimentRunner::chartData() const {
    std::vector<ChartSeries> charts;
    if (!hasDef_ || ctx_.samples.empty()) return charts;
    if (result_.verdict.empty()) return charts;

    ChartSeries data;
    data.title = def_.chartTitle;
    data.xLabel = def_.chartXLabel;
    data.yLabel = def_.chartYLabel;
    if (def_.id == ExperimentId::KeplerThirdLaw) {
        for (const auto& p : ctx_.samples) { data.x.push_back(p.x); data.y.push_back(p.y); }
        charts.push_back(data);
        ChartSeries fit;
        fit.title = "fitted T^2";
        fit.xLabel = data.xLabel;
        fit.yLabel = data.yLabel;
        const double slope = result_.measured.count("slope") ? result_.measured.at("slope") : 0.0;
        const double intercept = result_.measured.count("intercept") ? result_.measured.at("intercept") : 0.0;
        if (!data.x.empty() && std::isfinite(slope)) {
            fit.x = {*std::min_element(data.x.begin(), data.x.end()),
                     *std::max_element(data.x.begin(), data.x.end())};
            for (double x : fit.x) fit.y.push_back(slope * x + intercept);
            charts.push_back(fit);
        }
    } else if (def_.id == ExperimentId::ConservationAudit) {
        ChartSeries de = data, dl = data;
        de.title = "dE / E0";
        dl.title = "dL / L0";
        for (const auto& p : ctx_.samples) {
            de.x.push_back(p.t); de.y.push_back(p.x);
            dl.x.push_back(p.t); dl.y.push_back(p.y);
        }
        charts.push_back(de);
        charts.push_back(dl);
    } else {
        for (const auto& p : ctx_.samples) { data.x.push_back(p.t); data.y.push_back(p.x); }
        charts.push_back(data);
    }
    return charts;
}

} // namespace gs
