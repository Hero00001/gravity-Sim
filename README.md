# سديم

سديم (Sadim) is a 3D gravity lab for Windows. It solves Newtonian gravity in SI units and lets you put bodies in space, watch their orbits, and measure what happens. You can drop a star, fling a moon past it, pause, speed up time, or check how much energy the solver drifts over ten thousand steps.

![The inner solar system zoomed in, with lit spheres, trails and the curved grid](screenshots/zoomed.png)

## Why I made it

I wanted to poke at gravity with my hands instead of reading about it. It started with a silly question: can I get a triangle on screen? The first thing I rendered was an orange triangle (`3D_test.cpp` is still in the repo as a souvenir, though it's no longer built). I kept going because seeing an orbit respond to a body I just placed felt different from watching a textbook animation.

That's still what drives the project. It should feel like an instrument you can trust, not a screen saver.

## What it looks like

On launch you get the Solar System, a short three-step ribbon, and a clean canvas. Press **H** or switch to Lab to open the panels.

![First launch: the Solar System at default framing](screenshots/explore.png)

Lab mode opens the drawers and the live plot dock. The grid switches to flat so measurements aren't sitting on top of an illustration. Energy and angular momentum drift, separation and speed plot in real time, and the bottom row shows the current and maximum drift.

![Lab mode with the instrument panels and drift plots](screenshots/lab.png)

The bodies you see at wide zoom are small round markers at their true positions. Scroll in and they turn into real spheres with trails and lit surfaces. Nothing gets inflated enough to cover another body's position, so the inner planets never smear across the Sun.

## What it does

The physics core is double precision SI: metres, kilograms, seconds, and the measured gravitational constant `G = 6.67430e-11`. Every body attracts every other with `F = G·m₁·m₂/r²`. A leapfrog kick-drift-kick integrator at a fixed `1/480 s` step keeps orbits closed over long runs, and Plummer softening keeps the force finite when bodies pass close. Above 64 bodies an octree replaces the direct all-pairs sum; both paths use the same pair softening and agree to better than 1%.

When bodies overlap they merge, conserving mass and momentum. The radius you see comes from mass and density, with a visual floor derived from the smallest gap between bodies in the scene. Physics always uses the true radius.

The curved grid is a picture of a potential well, not general relativity. Its depth tracks each body's Schwarzschild radius so mass ordering is preserved, but the absolute depth is exaggerated to make it visible at astronomical scales. Whenever the bent grid is on, the interface says so. Lab mode defaults to flat.

On top of that sits a measurement layer:

- Energy and angular momentum computed with the same softening as the force solver, so drift reflects the integrator rather than a softening offset.
- Live orbital elements (`a`, `e`, `i`, `Ω`, `ω`, `T`), dominant attractor selection, and a warning when third-body perturbation makes a two-body estimate unreliable.
- A predicted conic while you place a body, plus circular and escape velocity snaps (**C** / **E**).
- CSV export of the drift history to `%APPDATA%\Sadim\diagnostics.csv` for lab reports.
- Three guided setups in Lab: Kepler's third law (fits `T²` against `a³`), slingshot `Δv`, and a conservation audit with adjustable step size and softening.
- Deterministic replay in Validate: record a run to a tick-stamped command log with checkpoints, then play, pause, single-step, or jump to a checkpoint and get the same state at any frame rate.

## Getting started

Download the release zip, extract the folder, and double-click `sadim.exe`. No installer, no compiler, no VC++ runtime needed. Or build from source:

```bat
cmake -S . -B build -G "Visual Studio 17 2022"
cmake --build build --config Debug
build\Debug\sadim.exe
```

MinGW-w64 works too with `-G "MinGW Makefiles"`. GLFW, GLEW, GLM, Dear ImGui, ImPlot and the IBM Plex fonts are vendored in `third_party/`, so there's nothing to install first. You need Windows x64, CMake 3.16+, a C++20 compiler, and an OpenGL 3.3 capable GPU.

To stage the same self-contained folder the release uses:

```bat
cmake --build build --config Release --target sadim_release
```

That fills `release/sadim/` with `sadim.exe`, `glfw3.dll`, `glew32.dll`, the font and wordmark folders, licence notices, and this README. Copy the whole folder wherever you like.

## Controls

| Input | Action |
|---|---|
| W / A / S / D | Move the camera |
| Space / Left Shift | Move the camera up / down |
| Right-drag or middle-drag | Look around (middle-drag works while placing too) |
| Scroll | Zoom, or push/pull a body while placing |
| **1** / **2** / **3** / **4** | Presets: Solar System / Binary Stars / Slingshot / Chaos disk |
| Left click (empty space) | Drop a body; hold to adjust before releasing |
| Arrow keys (while placing) | Nudge the body in the camera X/Y plane |
| Right-click hold (while placing) | Grow the body's mass |
| Esc (while placing) | Cancel placement |
| Left click (on a body) | Select it (dashed violet ring) |
| Drag (on a body) | Grab and fling with pointer velocity |
| **F** / Delete | Toggle camera follow / remove the selected body |
| **C** / **E** | Snap launch or selected body to circular / escape speed |
| **P** / **.** | Pause / resume, or single-step while paused |
| **=** / **−** / **0** | Time scale up / down / back to real time |
| **H** / **F1** | Toggle panels / toggle the full key reference |
| **[** / **]** | Trail length down / up |
| **F5** / **F9** / **F10** | Quicksave / quickload / reset to snapshot |
| **Q** | Quit |

The cursor stays visible on purpose. Looking around is a held right-drag rather than captured mouse-look, because GLFW's captured-cursor mode reports an unbounded virtual position that breaks click targeting.

## How the numbers work

Every body's radius comes from `r = (3m / 4πρ)^(1/3)`, so a sphere of rock or gas scales the way you'd expect. The simulation advances with a fixed internal timestep (`SIM_DT = 1/480 s`) and a leapfrog KDK integrator, which is frame-rate independent: 60 fps and 240 fps produce the same trajectory. Each frame pays `elapsed × timeScale` simulated seconds, growing the sub-step only when the step budget would otherwise bind.

Pair softening is `ε = max(0.10·(R₁+R₂), 5e4 m)`, shared by the direct and octree paths. Selection and hover picking recompute the view-projection matrix once per frame, not once per body.

Scene files are plain text `.gsim`, one body per line:

```
gsim 2
timescale 1e+06
grid bend 500000 40
refradius 450000
body px py pz vx vy vz mass density r_file cr cg cb ca [glow]
```

`r_file` is derived from mass and density, not an independent radius. It's checked on load against `cbrt(3m / 4πρ)` to `max(1e-6·r, 1e-9)`, and a mismatch is rejected with a line number. Numbers are written with 17 significant digits and LF endings; v1 files still load. Save → load → save is byte-identical for all four presets.

The windowed build has no console. Startup, GLFW, shader and save/load errors go to `%LOCALAPPDATA%\Sadim\sadim.log`, falling back to `sadim.log` beside the exe.

## Project layout

```
src/
├── app/      # main loop, input state machine, buffered GLFW events, GLFW test seam
├── core/     # append-only UTF-8 logger, Windows path resolution
├── physics/  # body, world, Barnes-Hut, scene I/O, diagnostics, orbital elements,
│             # guided experiments, deterministic replay
├── render/   # starfield, two-tier grid, trails, glow halos, bodies, conic, rings,
│             # vignette, screen-space sizing math
└── ui/       # ImGui panels, ImPlot charts, observatory theme, font atlas, GL state guard
tests/        # nine CTest suites
third_party/  # vendored libraries, fonts, wordmark, NOTICES.md
cmake/        # release staging script
```

## Tests

```bat
ctest --test-dir build --build-config Debug
```

Nine suites cover physics (frame-rate independence, merges, softening, scene round-trips, Barnes-Hut cross-check, visual size invariants), render geometry and projected-size math, headless input and focus recovery, diagnostics and CSV, orbital elements and conic preview, UI-versus-canvas event routing, camera framing, guided experiments, and deterministic replay. Everything passes in Debug and Release.

## Limitations

- CPU only and single-threaded. Barnes-Hut handles hundreds of bodies smoothly; a million-body galaxy would need a GPU port.
- The bent grid is an illustration with exaggerated depth, not a relativistic embedding.
- Looking around requires holding a mouse button, for the click-targeting reason above.
- Quicksave is a single slot at `%APPDATA%\Sadim\quicksave.gsim`.
- Build scripts and prebuilt libraries target x64 Windows.

Things I'd like to add next: a real Schwarzschild embedding mode, named save slots with a scene browser, and a compute-shader Barnes-Hut pass.

## Credits

Code by [Hero00001](https://github.com/Hero00001). Vendored libraries and their licences:

- [GLFW](https://www.glfw.org/) — zlib
- [GLEW](https://glew.sourceforge.net/) — BSD-style
- [GLM](https://github.com/g-truc/glm) — Happy Bunny / MIT
- [Dear ImGui](https://github.com/ocornut/imgui) — MIT
- [ImPlot](https://github.com/epezent/implot) — MIT
- [IBM Plex Sans / Mono](https://www.ibm.com/plex/) — SIL Open Font License 1.1
- [stb_image](https://github.com/nothings/stb) — public domain / MIT

Full notices are in `third_party/NOTICES.md`. The project code itself has no license file yet; if you want to reuse or build on it, get in touch.
