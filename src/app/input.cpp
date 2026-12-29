#include "app/input.hpp"
#include "core/logger.hpp"
#include "core/paths.hpp"
#include "physics/constants.hpp"
#include <GLFW/glfw3.h>
#include <cmath>
#include <algorithm>
#include <filesystem>
#include <stdexcept>

namespace fs = std::filesystem;
namespace gs::app {

void Input::resetInteraction() {
    mode_ = Mode::Idle;
    placingId_ = 0;
    grabbing_ = false;
    grabbedId_ = 0;
    pendingPress_ = false;
    lookHeld_ = false;
    rmbHeld_ = false;
    hoverId_ = 0;
    selectedId_ = 0;
    if (world_) {
        for (auto& b : world_->bodies) b.grabbed = false;
    }
    followId_ = 0;
    if (cam_) cam_->stopFollow();
}

void Input::onFocusLost() {
    focused_ = false;
    needsReconcile_ = true;
    dropGhostBodies();
    resetInteraction();
}

void Input::onFocusGained() {
    focused_ = true;
    needsReconcile_ = true;
}

void Input::reconcileHeldButtons(IGlfwBackend& backend) {
    if (!focused_) {
        rmbHeld_ = false;
        lookHeld_ = false;
        pendingPress_ = false;
        return;
    }
    if (!needsReconcile_) return;
    needsReconcile_ = false;
    const int right = backend.getMouseButton(GLFW_MOUSE_BUTTON_RIGHT);
    const int middle = backend.getMouseButton(GLFW_MOUSE_BUTTON_MIDDLE);
    if (right != GLFW_PRESS) rmbHeld_ = false;
    if (right != GLFW_PRESS && middle != GLFW_PRESS) lookHeld_ = false;
}

void Input::dropGhostBodies() {
    if (!world_) return;
    for (auto it = world_->bodies.begin(); it != world_->bodies.end();) {
        if (it->ghost) {
            emitCommand(gs::CommandKind::CancelPlace, it->id);
            it = world_->bodies.erase(it);
        } else ++it;
    }
}

void Input::emitCommand(gs::CommandKind kind, std::uint64_t bodyId,
                        double p1, double p2, double p3, std::uint32_t flags,
                        std::uint64_t tickOverride, std::string sceneSnapshot) const {
    if (!commandSink_ || !world_) return;
    gs::ReplayCommand cmd;
    cmd.tick = tickOverride ? tickOverride : world_->tick;
    cmd.kind = kind;
    cmd.bodyId = bodyId;
    cmd.p1 = p1; cmd.p2 = p2; cmd.p3 = p3;
    cmd.flags = flags;
    cmd.sceneSnapshot = std::move(sceneSnapshot);
    commandSink_(cmd);
}

void Input::adoptScene(const std::string& name, double refRadiusUnits,
                       double framingRadiusUnits) {
    resetInteraction();
    sceneName_ = name;
    refRadiusUnits_ = refRadiusUnits;
    gridCfg_.mode = gs::render::GridMode::Flat;
    if (world_) snapshot_ = gs::snapshotFromWorld(*world_, name, toSceneGrid(gridCfg_), refRadiusUnits);
    ++sceneEpoch_;
    if (cam_) cam_->frameScene(framingRadiusUnits > 0.0
                                   ? framingRadiusUnits
                                   : (world_ ? world_->contentFramingRadiusUnits(refRadiusUnits)
                                             : refRadiusUnits));
}

void Input::update(IGlfwBackend& backend, InputContext& ctx) {
    world_ = ctx.world;
    cam_ = ctx.cam;
    fbw_ = ctx.fbw; fbh_ = ctx.fbh;
    reconcileHeldButtons(backend);

    // Poll camera flight every frame instead of only on key events, so WASD stays smooth.
    // Speed scales with
    // the distance from the origin so navigation feels the same in every scene: crossing
    // the Solar System (≈1e6 units out) must not take minutes, while nudging around the
    // Chaos disk (≈2e4 units) must not teleport.
    const float speed = std::max(5000.0f, 0.5f * glm::length(cam_->pos)) * float(ctx.frameDelta);
    if (ctx.allowCameraKeys) {
        if (backend.getKey(GLFW_KEY_W) == GLFW_PRESS) cam_->pos += speed * cam_->front();
        if (backend.getKey(GLFW_KEY_S) == GLFW_PRESS) cam_->pos -= speed * cam_->front();
        if (backend.getKey(GLFW_KEY_A) == GLFW_PRESS) cam_->pos -= speed * cam_->right();
        if (backend.getKey(GLFW_KEY_D) == GLFW_PRESS) cam_->pos += speed * cam_->right();
        if (backend.getKey(GLFW_KEY_SPACE) == GLFW_PRESS) cam_->pos += speed * cam_->up();
        if (backend.getKey(GLFW_KEY_LEFT_SHIFT) == GLFW_PRESS) cam_->pos -= speed * cam_->up();
    }

    // RMB mass growth while placing (single growth path).
    if (mode_ == Mode::Placing && rmbHeld_) {
        for (auto& b : world_->bodies)
            if (b.id == placingId_) b.mass *= std::exp(2.0 * ctx.frameDelta);
    }

    // Follow: lock camera to the followed body each frame (after the WASD poll, so it wins).
    if (followId_ != 0) {
        bool found = false;
        for (const auto& b : world_->bodies) {
            if (b.id == followId_) {
                cam_->updateFollow(glm::vec3(b.position) / float(gs::UNIT));
                found = true;
                break;
            }
        }
        if (!found) { cam_->stopFollow(); followId_ = 0; }   // followed body merged/removed
    }

    // Grab: track pointer velocity (units/sec) for the fling on release.
    if (grabbing_) {
        const glm::vec3 cur = grabPlanePointUnits(lastX_, lastY_);
        const double dt = std::max(ctx.frameDelta, 1e-3);
        const glm::vec3 vel = (cur - grabPrevUnits_) / float(dt);
        grabVelUnits_ = grabVelUnits_ * 0.5f + vel * 0.5f;
        grabPrevUnits_ = cur;
    }

    // Hover feedback: what is under the cursor right now (skipped while busy).
    hoverId_ = (mode_ == Mode::Idle && !grabbing_) ? pickBody(lastX_, lastY_) : 0;
}

bool Input::snapVelocity(gs::SnapKind kind) {
    if (!world_) return false;
    const std::uint64_t target = (mode_ == Mode::Placing) ? placingId_ : selectedId_;
    if (target == 0) return false;
    for (auto& b : world_->bodies) {
        if (b.id == target) {
            OrbitalAnalyzer analyzer;
            if (!analyzer.snapVelocity(b, *world_, kind)) return false;
            emitCommand(kind == gs::SnapKind::Circular ? gs::CommandKind::SnapCircular
                                                       : gs::CommandKind::SnapEscape,
                        target, 0.0, 0.0, 0.0, mode_ == Mode::Placing ? 1u : 0u);
            return true;
        }
    }
    return false;
}

void Input::onCursor(double x, double y) {
    if (firstMouse_) { lastX_ = float(x); lastY_ = float(y); firstMouse_ = false; return; }
    const float dx = float(x) - lastX_;
    const float dy = float(y) - lastY_;
    lastX_ = float(x); lastY_ = float(y);

    // Dragging a body: the pointer drives its position on the grab plane.
    if (grabbing_) {
        const glm::vec3 p = grabPlanePointUnits(float(x), float(y));
        for (auto& b : world_->bodies)
            if (b.id == grabbedId_) { b.position = glm::dvec3(p) * double(gs::UNIT); break; }
        return;
    }

    // Look around only while a look button is held (RMB, or MMB while placing).
    if (lookHeld_) cam_->rotate(dx * 0.12f, -dy * 0.12f);

    // Promote a press into a grab once the pointer moves > 5 px from the press point
    // A short press with little pointer movement counts as a click, not a drag.
    if (pendingPress_ && !lookHeld_) {
        const float ddx = float(x) - pressX_, ddy = float(y) - pressY_;
        if (std::sqrt(ddx * ddx + ddy * ddy) > 5.0f) {
            grabbing_ = true;
            grabbedId_ = pressBodyId_;
            pendingPress_ = false;
            for (auto& b : world_->bodies) {
                if (b.id == grabbedId_) {
                    b.grabbed = true;
                    grabPlaneCenter_ = glm::vec3(b.position) / float(gs::UNIT);
                    grabPrevUnits_ = grabPlaneCenter_;
                    grabVelUnits_ = glm::vec3(0.0f);
                    break;
                }
            }
        }
    }
}

void Input::startPlacing() {
    gs::Body b;
    b.mass = 1e22;
    b.density = 3344.0;
    b.color = {0.9f, 0.4f, 0.2f, 1.0f};
    b.ghost = true;
    b.trail.setCap(kTrailCaps[trailCapIdx_]);
    // Spawn along the cursor ray, a fraction of the view distance ahead, so the body
    // appears exactly where the user clicked. Work in world-units and convert once.
    const float viewDist = std::max(glm::length(cam_->pos), 100.0f);   // units
    const float d0 = viewDist * 0.25f;                                 // units
    glm::vec3 dir = cam_->front();
    if (fbw_ > 0 && fbh_ > 0) {
        const float aspect = float(fbw_) / float(fbh_);
        const float ndcX = (lastX_ / float(fbw_)) * 2.0f - 1.0f;
        const float ndcY = 1.0f - (lastY_ / float(fbh_)) * 2.0f;
        dir = cam_->unprojectDir(ndcX, ndcY, aspect);
    }
    const glm::vec3 spawnUnits = cam_->pos + dir * d0;
    b.position = glm::dvec3(spawnUnits) * double(gs::UNIT);
    placingId_ = world_->spawn(b);
    mode_ = Mode::Placing;
    emitCommand(gs::CommandKind::PlaceBody, placingId_, b.position.x, b.position.y, b.position.z, 1u);
}

void Input::finishPlacing(bool cancel) {
    if (mode_ != Mode::Placing) return;
    if (cancel) {
        world_->removeById(placingId_);
        emitCommand(gs::CommandKind::CancelPlace, placingId_);
    } else {
        for (auto& b : world_->bodies)
            if (b.id == placingId_) {
                b.ghost = false;
                emitCommand(gs::CommandKind::SetMass, b.id, b.mass);
                emitCommand(gs::CommandKind::SetVelocity, b.id,
                            b.velocity.x, b.velocity.y, b.velocity.z);
                break;
            }
    }
    mode_ = Mode::Idle;
    placingId_ = 0;
}

// Screen-space pick: project each body to NDC, measure pixel distance to the cursor,
// accept the nearest within max(20px, projectedRadius+8px). Returns 0 if none.
std::uint64_t Input::pickBody(float px, float py) {
    if (!world_ || !cam_) return 0;
    const float aspect = (fbh_ > 0) ? float(fbw_) / float(fbh_) : 1.0f;
    float bestD = 1e30f; std::uint64_t best = 0;
    for (const auto& b : world_->bodies) {
        if (b.ghost) continue;
        const glm::vec3 u = glm::vec3(b.position) / float(gs::UNIT);
        const glm::vec3 ndc = cam_->projectToNDC(u, aspect);
        if (ndc.z < -1.0f || ndc.z > 1.0f) continue;
        const float sx = (ndc.x * 0.5f + 0.5f) * float(fbw_);
        const float sy = (1.0f - (ndc.y * 0.5f + 0.5f)) * float(fbh_);
        const float dx = sx - px, dy = sy - py;
        const float d = std::sqrt(dx * dx + dy * dy);
        const float dispU = float(world_->displayRadius(b) / gs::UNIT);
        const glm::vec3 edge = cam_->projectToNDC(u + cam_->right() * dispU, aspect);
        float thr = 20.0f;
        if (edge.z > -1.0f && edge.z < 1.0f) {
            const float ex = (edge.x * 0.5f + 0.5f) * float(fbw_);
            const float ey = (1.0f - (edge.y * 0.5f + 0.5f)) * float(fbh_);
            thr = std::max(20.0f, std::sqrt((ex - sx) * (ex - sx) + (ey - sy) * (ey - sy)) + 8.0f);
        }
        if (d <= thr && d < bestD) { bestD = d; best = b.id; }
    }
    return best;
}

// Intersect the cursor ray with the fixed grab plane (through the body at grab start, normal = camera front).
glm::vec3 Input::grabPlanePointUnits(float px, float py) {
    const float aspect = (fbh_ > 0) ? float(fbw_) / float(fbh_) : 1.0f;
    const float ndcX = (px / float(fbw_)) * 2.0f - 1.0f;
    const float ndcY = 1.0f - (py / float(fbh_)) * 2.0f;
    const glm::vec3 dir = cam_->unprojectDir(ndcX, ndcY, aspect);
    return gs::render::Camera::rayPlaneIntersect(cam_->pos, dir, grabPlaneCenter_, cam_->front());
}

void Input::onMouseButton(int button, int action) {
    if (button == GLFW_MOUSE_BUTTON_LEFT) {
        if (action == GLFW_PRESS) {
            if (mode_ == Mode::Placing) return;            // ignore extra press while placing
            const float px = lastX_, py = lastY_;
            std::uint64_t hit = pickBody(px, py);
            if (hit != 0) {
                pendingPress_ = true;
                pressBodyId_ = hit;
                pressX_ = px; pressY_ = py;
            } else {
                startPlacing();                            // empty space → spawn
            }
        } else if (action == GLFW_RELEASE) {
            if (mode_ == Mode::Placing) {
                finishPlacing(false);
            } else if (grabbing_) {
                for (auto& b : world_->bodies) {
                    if (b.id == grabbedId_) {
                        glm::dvec3 v = glm::dvec3(grabVelUnits_) * gs::UNIT;   // units/s → m/s
                        const double sp = glm::length(v);
                        if (sp > 1e8) v *= 1e8 / sp;                          // clamp fling speed
                        b.velocity = v;
                        b.grabbed = false;
                        emitCommand(gs::CommandKind::SetVelocity, b.id, v.x, v.y, v.z);
                        break;
                    }
                }
                grabbing_ = false; grabbedId_ = 0;
            } else if (pendingPress_) {
                // Click without drag → select (a moved pointer was promoted to a grab).
                const float ddx = lastX_ - pressX_, ddy = lastY_ - pressY_;
                if (std::sqrt(ddx * ddx + ddy * ddy) <= 5.0f) selectedId_ = pressBodyId_;
                pendingPress_ = false;
            }
        }
    }
    if (button == GLFW_MOUSE_BUTTON_RIGHT) {
        if (action == GLFW_PRESS) {
            if (grabbing_) return;                          // never look while dragging a body
            if (mode_ == Mode::Placing) rmbHeld_ = true;   // grow the body being placed
            else                        lookHeld_ = true;  // otherwise: look around
        } else {
            rmbHeld_ = false;
            lookHeld_ = false;
        }
    }
    // Middle button always looks (so the view can be turned while placing, too).
    if (button == GLFW_MOUSE_BUTTON_MIDDLE)
        lookHeld_ = (action == GLFW_PRESS) && !grabbing_;
}

void Input::onScroll(double yoffset) {
    if (mode_ == Mode::Placing) {
        for (auto& b : world_->bodies) {
            if (b.id != placingId_) continue;
            const glm::vec3 units = glm::vec3(b.position) / float(gs::UNIT);
            const float d = glm::length(units - cam_->pos);
            const glm::vec3 away = (d > 1e-3f) ? (units - cam_->pos) / d : cam_->front();
            const glm::vec3 moved = units + away * float(yoffset) * 0.1f * d;
            b.position = glm::dvec3(moved) * double(gs::UNIT);
            emitCommand(gs::CommandKind::SetPosition, b.id,
                        b.position.x, b.position.y, b.position.z);
        }
    } else {
        const float d = std::max(glm::length(cam_->pos), 500.0f);
        const float dir = (yoffset > 0.0) ? 1.0f : -1.0f;
        cam_->pos += cam_->front() * dir * 0.2f * d;
    }
}

void Input::onKey(int key, int action, int) {
    if (action != GLFW_PRESS && action != GLFW_REPEAT) return;

    if (key == GLFW_KEY_Q) quitRequested = true;
    if (key == GLFW_KEY_P && action == GLFW_PRESS) {
        world_->paused = !world_->paused;
        emitCommand(gs::CommandKind::TogglePause, 0, 0.0, 0.0, 0.0, world_->paused ? 1u : 0u);
    }
    if (key == GLFW_KEY_PERIOD && world_->paused && action == GLFW_PRESS) {
        world_->stepOnce();                                   // single-step while paused
        emitCommand(gs::CommandKind::SingleStep);
    }

    if (key == GLFW_KEY_LEFT_BRACKET && action == GLFW_PRESS && trailCapIdx_ > 0) {
        --trailCapIdx_;
        world_->setTrailCap(kTrailCaps[trailCapIdx_]);
    }
    if (key == GLFW_KEY_RIGHT_BRACKET && action == GLFW_PRESS && trailCapIdx_ < 5) {
        ++trailCapIdx_;
        world_->setTrailCap(kTrailCaps[trailCapIdx_]);
    }

    // Time controls: = / - step time scale by about x√10 (range 1e-3..1e7); 0 returns to real time.
    if (key == GLFW_KEY_EQUAL && action == GLFW_PRESS)
        world_->timeScale = std::min(world_->timeScale * std::sqrt(10.0), 1e7);
    if (key == GLFW_KEY_MINUS && action == GLFW_PRESS)
        world_->timeScale = std::max(world_->timeScale / std::sqrt(10.0), 1e-3);
    if (key == GLFW_KEY_0 && action == GLFW_PRESS)
        world_->timeScale = 1.0;
    // H toggles the HUD.
    if (key == GLFW_KEY_H && action == GLFW_PRESS) hudVisible_ = !hudVisible_;
    // F1 toggles the full key reference.
    if (key == GLFW_KEY_F1 && action == GLFW_PRESS) helpVisible_ = !helpVisible_;

    // Snap launch speed: C circular orbit, E escape speed on the placing or selected body.
    if (key == GLFW_KEY_C && action == GLFW_PRESS) (void)snapVelocity(gs::SnapKind::Circular);
    if (key == GLFW_KEY_E && action == GLFW_PRESS) (void)snapVelocity(gs::SnapKind::Escape);

    // Preset scenes 1-4.
    if (action == GLFW_PRESS && key >= GLFW_KEY_1 && key <= GLFW_KEY_4)
        loadPreset(key - GLFW_KEY_1 + 1);
    // Save / load / reset. quicksave and quickload log their own failures.
    if (action == GLFW_PRESS && key == GLFW_KEY_F5) (void)quicksave();
    if (action == GLFW_PRESS && key == GLFW_KEY_F9) (void)quickload();
    if (action == GLFW_PRESS && key == GLFW_KEY_F10) resetToSnapshot();

    // Follow toggle on the selected body (F).
    if (key == GLFW_KEY_F && action == GLFW_PRESS && selectedId_ != 0) {
        if (followId_ == selectedId_) { cam_->stopFollow(); followId_ = 0; }
        else {
            for (const auto& b : world_->bodies) {
                if (b.id == selectedId_) {
                    cam_->startFollow(glm::vec3(b.position) / float(gs::UNIT));
                    followId_ = selectedId_;
                    break;
                }
            }
        }
    }
    // Delete removes the selected body.
    if (key == GLFW_KEY_DELETE && action == GLFW_PRESS && selectedId_ != 0) {
        if (followId_ == selectedId_) { cam_->stopFollow(); followId_ = 0; }
        emitCommand(gs::CommandKind::RemoveBody, selectedId_);
        world_->removeById(selectedId_);
        selectedId_ = 0;
    }
    // Esc cancels a placement, otherwise deselects.
    if (key == GLFW_KEY_ESCAPE && action == GLFW_PRESS) {
        if (mode_ == Mode::Placing) { finishPlacing(true); return; }
        selectedId_ = 0;
        pendingPress_ = false;
    }

    // Arrow-key nudge while placing, sized at 5% of the view distance.
    if (mode_ == Mode::Placing) {
        for (auto& b : world_->bodies) {
            if (b.id != placingId_) continue;
            const glm::vec3 units = glm::vec3(b.position) / float(gs::UNIT);
            const float d = glm::length(units - cam_->pos);
            const float stepUnits = 0.05f * d;
            glm::vec3 delta(0.0f);
            if (key == GLFW_KEY_UP)    delta += cam_->up();
            if (key == GLFW_KEY_DOWN)  delta -= cam_->up();
            if (key == GLFW_KEY_RIGHT) delta += cam_->right();
            if (key == GLFW_KEY_LEFT)  delta -= cam_->right();
            b.position = glm::dvec3(units + delta * stepUnits) * double(gs::UNIT);
            emitCommand(gs::CommandKind::SetPosition, b.id,
                        b.position.x, b.position.y, b.position.z);
            break;
        }
    }
}

gs::render::GridConfig Input::toGridConfig(const gs::SceneGrid& g) {
    gs::render::GridConfig c;
    c.mode = g.mode == gs::SceneGridMode::Flat ? gs::render::GridMode::Flat
            : g.mode == gs::SceneGridMode::Off  ? gs::render::GridMode::Off
                                               : gs::render::GridMode::Bend;
    c.sizeUnits = g.sizeUnits;
    c.divisions = g.divisions;
    return c;
}

gs::SceneGrid Input::toSceneGrid(const gs::render::GridConfig& c) {
    gs::SceneGrid g;
    g.mode = c.mode == gs::render::GridMode::Flat ? gs::SceneGridMode::Flat
            : c.mode == gs::render::GridMode::Off  ? gs::SceneGridMode::Off
                                                  : gs::SceneGridMode::Bend;
    g.sizeUnits = c.sizeUnits;
    g.divisions = c.divisions;
    return g;
}

std::string Input::quicksavePath() const {
    return (gs::core::Paths::dataDir() / "quicksave.gsim").string();
}

void Input::loadPreset(int n) {
    if (!world_) return;
    gs::Scene s = gs::preset(n);
    if (s.bodies.empty()) return;
    const std::uint64_t tick = world_->tick;
    const bool wasPaused = world_->paused;
    gs::applySceneToWorld(*world_, s);
    world_->paused = wasPaused;
    world_->tick = tick;   // keep the timeline monotonic across scene resets
    ++sceneEpoch_;
    snapshot_ = s;
    sceneName_ = s.name;
    gridCfg_ = toGridConfig(s.grid);
    refRadiusUnits_ = s.refRadiusUnits;
    emitCommand(gs::CommandKind::LoadPreset, 0, 0.0, 0.0, 0.0,
                std::uint32_t(n) | (wasPaused ? 0x100u : 0u), tick);
    resetInteraction();
    if (cam_) cam_->frameScene(world_->contentFramingRadiusUnits(s.refRadiusUnits));
}

bool Input::quicksave() {
    if (!world_) return false;
    ++saveAttemptId_;
    const fs::path path = fs::path(quicksavePath());
    std::error_code ec;
    fs::create_directories(path.parent_path(), ec);
    if (ec) {
        GS_LOG_ERROR("cannot create quicksave directory '" << path.parent_path().string()
                     << "': " << ec.message());
        lastSaveOk_ = false;
        return false;
    }
    const gs::Scene s = gs::snapshotFromWorld(*world_, sceneName_,
                                              toSceneGrid(gridCfg_), refRadiusUnits_);
    try {
        if (!gs::saveScene(s, path.string())) {
            GS_LOG_ERROR("cannot write quicksave '" << path.string() << "'");
            lastSaveOk_ = false;
            return false;
        }
    } catch (const std::exception& e) {
        GS_LOG_ERROR("quicksave failed for '" << path.string() << "': " << e.what());
        lastSaveOk_ = false;
        return false;
    }
    GS_LOG_INFO("quicksave written to '" << path.string() << "'");
    lastSaveOk_ = true;
    return true;
}

bool Input::quickload() {
    if (!world_) return false;
    ++saveAttemptId_;
    const fs::path path = fs::path(quicksavePath());
    try {
        gs::Scene s = gs::loadScene(path.string());
        const std::uint64_t tick = world_->tick;
        const bool wasPaused = world_->paused;
        gs::applySceneToWorld(*world_, s);
        world_->paused = wasPaused;
        world_->tick = tick;   // keep the timeline monotonic across scene resets
        ++sceneEpoch_;
        snapshot_ = s;
        sceneName_ = s.name;
        gridCfg_ = toGridConfig(s.grid);
        refRadiusUnits_ = s.refRadiusUnits;
        emitCommand(gs::CommandKind::LoadScene, 0, 0.0, 0.0, 0.0,
                    wasPaused ? 1u : 0u, tick, gs::sceneToString(s));
        resetInteraction();
        if (cam_) cam_->frameScene(world_->contentFramingRadiusUnits(s.refRadiusUnits));
        GS_LOG_INFO("quickload succeeded from '" << path.string() << "'");
        lastSaveOk_ = true;
        return true;
    } catch (const std::exception& e) {
        GS_LOG_ERROR("quickload failed for '" << path.string() << "': " << e.what());
        lastSaveOk_ = false;
        return false;
    }
}

void Input::resetToSnapshot() {
    if (!world_ || snapshot_.bodies.empty()) return;
    const std::uint64_t tick = world_->tick;
    const bool wasPaused = world_->paused;
    gs::applySceneToWorld(*world_, snapshot_);
    world_->paused = wasPaused;
    world_->tick = tick;   // keep the timeline monotonic across scene resets
    ++sceneEpoch_;
    sceneName_ = snapshot_.name;
    gridCfg_ = toGridConfig(snapshot_.grid);
    refRadiusUnits_ = snapshot_.refRadiusUnits;
    emitCommand(gs::CommandKind::ResetSnapshot, 0, 0.0, 0.0, 0.0,
                wasPaused ? 1u : 0u, tick, gs::sceneToString(snapshot_));
    resetInteraction();
    if (cam_) cam_->frameScene(world_->contentFramingRadiusUnits(snapshot_.refRadiusUnits));
}

} // namespace gs::app
