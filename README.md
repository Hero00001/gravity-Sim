# سديم

A 3D gravity sandbox written in C++20 and OpenGL 3.3. You drop bodies into space, give them a nudge, and watch real Newtonian gravity pull them around. A live wireframe grid bends around the heavy bodies — a rough, visual take on how mass warps spacetime — and you can pause, rewind, load preset systems, or fling a planet past a star with the mouse.

## Why I built this

I made this as an experiment combining two things I genuinely care about: physics and C++. I wanted to see whether a physical idea — gravity — could be turned into something you can poke at. Not a textbook animation, but a world where you can spawn a star, fling a moon past it, hold a button and grow a body until the whole grid sinks toward it.

It started with the embarrassingly basic question of whether I could even get a triangle on screen. The very first thing I rendered was an orange triangle (`3D_test.cpp`, kept in the repo as a historical hello-world even though it is no longer part of the build) — and that little triangle is the whole reason I kept going. The project has a deeper personal meaning to me than most things I've coded. It's the first thing I built where I could *feel* the physics working under my own hands, and that feeling is why I kept coming back to experiment with it instead of moving on to something else.

## Features

- **Real Newtonian gravity in SI units** — every body attracts every other with F = G·m₁·m₂/r², using the actual gravitational constant and double-precision metres/kilograms. Orbits are physically correct, not hand-tuned.
- **Leapfrog (kick-drift-kick) integration** — a symplectic integrator, so orbits stay closed and energy doesn't drift over long runs.
- **Plummer softening** — a smooth ε softening (scaled to each pair's radii, with a 50 km floor) keeps the force finite at contact and stops singularities when bodies pass through each other.
- **Momentum-conserving merges** — when two bodies overlap they coalesce into one: mass and momentum are conserved, density is mass-weighted, and the larger body's colour survives.
- **Barnes-Hut O(n log n) gravity** — for more than 64 bodies an octree approximation replaces the O(n²) all-pairs sum, with θ = 0.5 and a cross-checked, sub-1% error against the exact solver (CTest #11).
- **3D free-fly camera** — WASD to move, right-drag to look, scroll to zoom. Fly speed scales with your distance from the origin, so navigation feels the same in every scene.
- **Spawn, select, follow, grab & fling** — left-click empty space drops a new body where you clicked; left-click a body selects it (a dashed violet ring marks it); hover highlights what's under the cursor; drag a body to grab and reposition it, and release to fling it with the pointer's velocity.
- **Space-time grid** — a wireframe grid whose height dips into a smooth potential well around each body (depth proportional to its Schwarzschild radius, width scaled to the scene), so heavy objects visibly "sink" the sheet. Modes: **bend**, **flat**, or **off**. Grid lines are drawn in two ink tiers — every fourth line plus the two centre axes read brighter than the rest — with tick spacing still measured in scene units.
- **Layered space backdrop** — a deep-space clear colour, a 1600-star background that rides with the camera (dim stars cool blue-white, bright ones warming toward white), additive glow halos around self-luminous bodies, and a soft radial vignette that pulls the corners toward the indigo-charcoal backdrop. 4× MSAA and vsync are on by default.
- **Instrument UI (Dear ImGui + ImPlot, IBM Plex fonts)** — an Explore / Lab / Validate mode bar over one shared world, collapsible scene and body drawers, and a live ImPlot dock for energy and angular momentum drift, separation, and speed. Panel surfaces stay translucent (alpha at or below 0.6), section labels are dim uppercase and values bright, and selection uses a dashed violet ring plus the rare annotation colour so it never relies on colour alone. Toggle panels with **H**.
- **Launch helpers** — a predicted two-body conic preview while placing, circular and escape velocity snaps (**C** / **E**), and live orbital elements (`a`, `e`, `i`, `T`) with a warning when third-body perturbation makes the two-body estimate unreliable.
- **Measurement tools** — energy and angular momentum computed with the same Plummer softening as the force solver, current and maximum relative drift readouts, and CSV export (saved to `%APPDATA%\Sadim\diagnostics.csv`).
- **Guided experiments** — **Lab** mode loads three ready setups (Kepler's third law, slingshot delta-v, conservation audit) that reset the world, diagnostics and plots together, show the measured quantities beside the analytic prediction, and export the results to CSV.
- **Deterministic replay** — **Validate** mode records a run with a tick-stamped command log and checkpoints, then replays it tick for tick with play, pause, single-step and jump-to-checkpoint.
- **Onboarding and honest labels** — a dismissible three-step getting-started ribbon (remembered across launches), the full key reference behind **F1**, and an explicit label on the bent grid that its depth is exaggerated and not general relativity. **Lab** mode defaults the grid to flat.
- **Time controls** — pause/step (**P** / **.**), and a geometric time-scale dial (**=** speeds up by ×√10, **−** slows by /√10, **0** returns to real time). Useful for watching a solar system tick in seconds or a galaxy drift for millennia.
- **Preset scenes** — four one-key systems: **1** Solar System, **2** Binary Stars, **3** Slingshot, **4** Chaos disk.
- **Save / load / reset** — **F5** quicksaves the current world to `%APPDATA%\Sadim\quicksave.gsim`, **F9** reloads it, **F10** snaps back to the preset/loaded state you started from. Scenes use a plain-text `.gsim` format; a failed save or load is written to `%LOCALAPPDATA%\Sadim\sadim.log` (or `sadim.log` beside the exe if `%LOCALAPPDATA%` is unavailable).

## Requirements

- Windows x64 (developed and tested on Windows 10/11)
- CMake 3.16 or newer
- A C++20 compiler — Visual Studio 2022 (verified) or MinGW-w64 (MSYS2)
- An OpenGL 3.3 capable GPU / driver

GLFW, GLEW, GLM, Dear ImGui, ImPlot, and IBM Plex fonts are **vendored** in `third_party/`, so there is nothing to install before building — the project uses those copies directly.

## Building

From the repo root, with Visual Studio:

```bat
cmake -S . -B build -G "Visual Studio 17 2022"
cmake --build build --config Debug
```

With MinGW instead:

```bat
cmake -S . -B build -G "MinGW Makefiles"
cmake --build build
```

The build copies `glfw3.dll` and `glew32.dll`, the `fonts/` and `assets/` folders, and `NOTICES.md` next to the executable automatically. To run the sim:

```bat
build\Debug\sadim.exe
```

(With the MinGW generator the executable is at `build\sadim.exe`.)

The app launches straight into the **Solar System** preset with a short getting-started ribbon you can dismiss (it stays dismissed on later launches). Press **F1** any time for the full key reference.

## Release folder

To stage a self-contained folder that runs without a compiler or the VC++ redistributable, build the Release configuration and the `sadim_release` target:

```bat
cmake --build build --config Release --target sadim_release
```

That writes `release/sadim/` containing:

```
release/sadim/
├── sadim.exe                     # windowed (no console), static CRT
├── glfw3.dll
├── glew32.dll
├── fonts/                        # IBM Plex Sans Regular / SemiBold, IBM Plex Mono Regular, OFL.txt
├── assets/sadim_wordmark.png     # pre-rendered سديم wordmark
├── licenses/                     # GLM, GLFW, GLEW, Dear ImGui and ImPlot licence copies
├── NOTICES.md                    # aggregated third-party notices
└── README.md
```

Copy or zip the whole folder; double-clicking `sadim.exe` opens the Solar System preset. The folder is generated output and is ignored by git.

## Controls

| Input | Action |
|---|---|
| W / A / S / D | Move the camera |
| Space / Left Shift | Move the camera up / down |
| Right-drag (or middle-drag) | Look around — middle-drag works while placing too |
| Scroll | Zoom (or push/pull a body you're placing) |
| **1** / **2** / **3** / **4** | Load preset: Solar System / Binary Stars / Slingshot / Chaos |
| Left click (empty space) | Spawn a body where the cursor is pointing; hold and it stays "placing" |
| Arrow keys (while placing) | Nudge the new body in the camera X/Y plane |
| Right-click hold (while placing) | Grow the new body's mass |
| Left release (while placing) | Drop the body into the world |
| Esc (while placing) | Cancel the placement |
| Left click (on a body) | Select it (dashed violet ring) |
| Drag (on a body) | Grab and move it; release to fling with pointer velocity |
| **F** | Toggle camera follow on the selected body |
| Delete | Remove the selected body |
| **P** | Pause / resume the simulation |
| **.** (period) | Single-step the physics while paused |
| **=** / **−** | Increase / decrease the time scale (×√10 steps) |
| **0** | Reset the time scale to real time (×1) |
| **C** / **E** | Snap launch or selected body to circular / escape speed around its dominant attractor |
| **H** | Hide / show instrument panels |
| **F1** | Toggle the full key reference |
| **[** / **]** | Decrease / increase trail length |
| **F5** / **F9** / **F10** | Quicksave / quickload / reset to snapshot |
| **Q** | Quit |

> The cursor stays visible so screen-space picking works. Looking around is a held
> right-drag (or middle-drag) rather than free mouse-look — GLFW's captured-cursor mode
> reports an *unbounded* virtual position, which makes click-targeting impossible.

## How the physics works

Every body has a mass, a density, and a derived radius from r = (3m / 4πρ)^(1/3), so its on-screen size scales the way a real sphere of rock or gas would. State is stored in SI units as `double`: positions in metres, masses in kilograms, with `UNIT = 1e7` m/unit for the render mapping.

The simulation advances with a fixed internal timestep (`SIM_DT = 1/480 s`) and a leapfrog kick-drift-kick (KDK) integrator, so it is **frame-rate independent** — 60 fps and 480 fps stepping produce the same trajectory (CTest #1). Each frame's real elapsed time is clamped to 0.25 s. Every frame advances **exactly** `elapsed × timeScale` simulated seconds: normally with sub-steps of the preferred fixed size, and only when the step budget would otherwise bind (a slow frame, or a large time scale) does the sub-step grow to pay the whole debt. The sim therefore keeps the requested speed at *any* frame rate — the Solar System preset's ×1e6 runs an Earth year in ~31 s at 30 fps, 60 fps and 240 fps alike.

Bodies are drawn with a per-scene minimum radius derived from the scene's smallest body-to-body separation, so a displayed disc can never cover another body's position — the inner planets never smear over the Sun. Below that floor the radius is mapped compressively rather than clamped, so a heavier body still reads as bigger — the Sun does not render the same size as Mercury. A body whose projected size stays under a few pixels renders as a small screen-space marker at its exact position (self-luminous bodies get a tight glow halo) that resolves into a real sphere as you zoom in. Physics always uses the true physical radius.

Accelerations use Plummer softening: `a = G·m·d / (r² + ε²)^(3/2)`, where `ε = max(0.1·(R₁+R₂), 5e4 m)`. **Both solver paths use this same per-pair formula** — single-body octree leaves use the exact pair value and aggregated nodes use their largest member radius — so the forces do not change when the solver swaps at the 64-body threshold. For ≤ 64 bodies the exact O(n²) all-pairs sum runs; above that an octree (Barnes-Hut, θ = 0.5) approximates distant clusters by their centre of mass. Both paths are cross-checked to agree to better than 1% (CTest #11).

When two bodies overlap they merge: the survivor keeps the combined mass and momentum, its density is the mass-weighted mean, and the heavier original body's colour is retained. Ghost bodies (the body currently being placed, or one you're dragging) exert no force and receive none.

The grid bending is a **visualization, not real general relativity**. The true potential depth is proportional to a body's Schwarzschild radius divided by distance, which at astronomical scales is a needle — for the Sun at Earth's orbit it is ~1e-8 of the grid size, i.e. a dead-flat sheet. The renderer therefore keeps the physical ingredient (each well's depth tracks the body's Schwarzschild radius, so mass ordering is preserved) but gives the well a scene-relative width and depth, producing a visible funnel that reacts live as bodies move and grow. The base grid is built once per scene and never mutated; each frame a pure function produces a fresh displaced copy.

## Scene file format (`.gsim`)

Scenes are plain text, one body per line, easy to read and diff:

```
gsim 2
timescale 1e+06
grid bend 500000 40
refradius 450000
body px py pz vx vy vz mass density r_file cr cg cb ca [glow]
...
```

- `gsim 2` — format version written by the app; `gsim 1` files are still accepted.
- `timescale` — the time multiplier the scene was saved with (finite, >= 0).
- `grid` — `bend|flat|off`, grid half-size (units, > 0), divisions (>= 1).
- `refradius` — the scene's framing radius (units, > 0); drives the camera framing and bounds the visual body-size floor.
- `body` — position (m), velocity (m/s), mass (kg), density (kg/m³), `r_file`, and RGBA colour (0–1). **`r_file` is derived from mass and density as `r = cbrt(3m / 4πρ)`, not an independent radius.** On load it is checked against that formula to `max(1e-6 · r, 1e-9)` and a mismatch is rejected with a line number.
- `glow` — optional trailing literal token (allowed in both v1 and v2 files); marks a self-luminous body. Absent means false.

All numeric tokens are written with 17 significant digits, LF line endings and no trailing spaces. Save → load → save is byte-identical for all four presets, including glow. Load validation rejects missing grid lines, empty scenes, unknown tokens, non-finite values, non-positive masses/densities/radii, invalid grid settings and negative timescales.

## Project structure

```
sadim/
├── CMakeLists.txt            # Build script (vendored deps, MSVC + MinGW, release staging)
├── cmake/
│   └── stage_release.cmake   # Copies the runnable release folder
├── 3D_test.cpp               # Historical hello-world (not built; see "Why I built this")
├── src/
│   ├── app/
│   │   ├── main.cpp          # GLFW window, callback wiring, main loop
│   │   ├── input.cpp/.hpp    # camera, spawn/select/follow/grab, presets, save/load, velocity snaps
│   │   ├── event_queue.cpp/.hpp # buffered GLFW events routed after ImGui capture checks
│   │   └── glfw_seam.hpp     # IGlfwBackend / RealGlfwBackend / FakeGlfwBackend
│   ├── core/
│   │   ├── logger.cpp/.hpp   # append-only UTF-8 log + GLFW error sink
│   │   └── paths.cpp/.hpp    # exe dir, %LOCALAPPDATA%, %APPDATA% resolution
│   ├── render/
│   │   ├── renderer.cpp/.hpp  # starfield, two-tier grid, trails, glow, bodies, conic, rings, vignette
│   │   ├── mesh.cpp/.hpp      # sphere mesh generation
│   │   ├── grid.cpp/.hpp      # grid geometry + spacetime well displacement
│   │   ├── camera.hpp         # fly/follow camera
│   ├── ui/
│   │   ├── ui.cpp/.hpp        # ImGui instrument panels, modes, ribbon, toasts, CSV button
│   │   ├── plots.cpp/.hpp     # ImPlot live drift / separation / speed / Kepler tabs
│   │   ├── theme.cpp/.hpp     # observatory palette and film-graded body colours
│   │   ├── fonts.cpp/.hpp     # IBM Plex TTF atlas + Arabic wordmark texture
│   │   └── gl_state.cpp/.hpp  # RAII guard around OpenGL state shared with ImGui
│   ├── physics/
│   │   ├── world.cpp/.hpp     # body store, leapfrog step, merges, accelerations
│   │   ├── force_model.hpp    # IForceModel / IIntegrator seams
│   │   ├── scene.cpp/.hpp     # presets, save/load (.gsim v2), snapshot apply
│   │   ├── barnes_hut.cpp/.hpp# octree + O(n log n) acceleration
│   │   ├── diagnostics.cpp/.hpp # Plummer-consistent E/L drift history + CSV export
│   │   ├── orbital_elements.cpp/.hpp # two-body elements, conic preview, velocity snaps
│   │   ├── experiment.cpp/.hpp # guided setups, measurements and Kepler fit
│   │   ├── replay.cpp/.hpp    # tick-stamped command log and checkpoint replay
│   │   ├── body.hpp           # Body struct (mass, density, colour, trail)
│   │   ├── constants.hpp      # G, UNIT, etc.
├── tests/
│   ├── test_physics.cpp       # leapfrog, softness, merges, scenes, Barnes-Hut cross-check
│   ├── test_render.cpp        # mesh / grid geometry checks
│   ├── test_input.cpp         # headless input state machine, focus recovery
│   ├── test_diagnostics.cpp   # softened energy consistency, drift bounds, CSV validation
│   ├── test_elements.cpp      # orbital elements, conic preview vs World, velocity snaps
│   ├── test_event_queue.cpp   # UI-vs-canvas input routing and drag release delivery
│   ├── test_camera_framing.cpp # all four presets inside the camera frustum
│   ├── test_experiments.cpp   # guided setups, measurements, Kepler fit accuracy
│   └── test_replay.cpp        # deterministic replay and checkpoint jumps
├── third_party/
│   ├── glm/                   # GLM — header-only math library
│   ├── glew/                  # GLEW — headers + x64 DLL / import lib
│   ├── glfw/                  # GLFW 3.4 — headers + x64 DLL / import lib
│   ├── imgui/                 # Dear ImGui 1.91.8 + GLFW / OpenGL3 backends
│   ├── implot/                # ImPlot 0.16 — live 2D plots
│   ├── fonts/                 # IBM Plex Sans / Mono (SIL OFL 1.1)
│   ├── assets/                # pre-rendered Arabic wordmark PNG
│   └── NOTICES.md             # aggregated third-party licence notices
└── .vscode/                  # Build / run tasks for VS Code
```

## Tests

The project ships nine CTest suites:

```bat
ctest --test-dir build --build-config Debug
```

- **physics** — frame-rate independence, sub-step clamping, pause determinism, softening safety, the canonical pair-softening formula, orbit closure, momentum conservation, momentum-conserving merges, ghost-body isolation, energy boundedness, trail ring behaviour, preset sanity, scene round-trip byte-equality, exact time-scale fast-forward at 30/60/240 fps, the scene visual floor (its compressive size ordering, the honest-disc invariant that no displayed disc covers another body's position in any preset, and display-size monotonicity), solver-softening consistency between the direct and octree paths, solver-switch continuity at 65 bodies, and the Barnes-Hut vs direct-solver cross-check (< 1% max relative error, θ = 0.5).
- **render** — mesh and grid geometry sanity, immutable/pure grid displacement, the spacetime well being both visible and localized (a well, not a global tilt), and the projected-size math that drives the dot/sphere threshold (known-distance accuracy, proportionality, and the threshold flip).
- **input** — headless (no GLFW link) checks for input mode reset on preset load, quickload and snapshot reset, focus-loss recovery, RMB look suppression while grabbing, and deterministic camera movement through `FakeGlfwBackend`.
- **diagnostics** — finite-difference check that `-grad U` matches the softened force, 10,000-step energy and angular momentum drift bounds, ghost/grab/ill-conditioned-baseline flags, and CSV metadata and finiteness across all four presets.
- **elements** — circular, elliptical and inclined two-body elements, dominant attractor switching, velocity snaps, and conic preview matching the Plummer-softened trajectory (stationary and moving primaries).
- **event_queue** — UI mouse/keyboard capture never spawning or grabbing bodies, canvas drag release delivered after the pointer enters a panel, and focus-loss cleanup.
- **camera_framing** — all four presets project inside the camera frustum after `frameScene()`.
- **experiments** — the three guided setups reset world, diagnostics and plots; the Kepler fit recovers the expected slope to within 1% with R² above 0.999; slingshot and conservation audit report measured and analytic values.
- **replay** — recorded checkpoints reproduce body positions and velocities to at most 1e-9 relative at 30 fps and 240 fps, and a checkpoint jump restores the identical state.

## Known limitations & possible improvements

Limitations:

- Single-threaded and CPU-only; Barnes-Hut keeps hundreds of bodies smooth but a million-body galaxy would need a GPU port.
- The grid "bending" is an approximation drawn for effect, not actual general relativity — its *shape* follows a potential well and its *depth* tracks mass, but the absolute depth is exaggerated so it is visible at all.
- Looking around requires holding a mouse button (right or middle), because the cursor must stay visible for click-targeting.
- The build scripts and prebuilt libraries target x64 Windows.
- Quicksave is a single slot (`%APPDATA%\Sadim\quicksave.gsim`); there is no named-slot save browser yet.
- The app is a windowed (`/SUBSYSTEM:WINDOWS`) executable with no console; startup, GLFW, shader and save/load errors go to `%LOCALAPPDATA%\Sadim\sadim.log` (with `sadim.log` beside the exe as fallback).

Things I'd love to try next:

- A real Schwarzschild-embedding grid mode alongside the current visual one.
- Named save slots and a simple scene browser.
- A GPU (compute-shader) Barnes-Hut pass for true large-N scales.
- Guided physics experiments with T² vs a³ fitting and deterministic replay.

## Credits

- Code by [Hero00001](https://github.com/Hero00001)
- [GLFW](https://www.glfw.org/) — zlib license (see `third_party/glfw/LICENSE.md`)
- [GLEW](https://glew.sourceforge.net/) — BSD-style license (see `third_party/glew/LICENSE.txt`)
- [GLM](https://github.com/g-truc/glm) — Happy Bunny / MIT license (see `third_party/glm/copying.txt`)
- [Dear ImGui](https://github.com/ocornut/imgui) — MIT license, UI panels
- [ImPlot](https://github.com/epezent/implot) — MIT license, real-time plots
- [IBM Plex Sans / Mono](https://www.ibm.com/plex/) — SIL Open Font License 1.1
- [stb_image](https://github.com/nothings/stb) — public domain / MIT, wordmark texture loading

Aggregated notices for the vendored libraries are in `third_party/NOTICES.md`.

The project code itself currently has no license file — if you'd like to reuse or build on it, feel free to reach out.
