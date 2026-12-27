#pragma once

namespace gs::ui {

// Saves the OpenGL state shared between the 3D renderer and ImGui's OpenGL3 backend
// and restores it when the scope ends, so neither can leave the other misconfigured.
class GlStateGuard {
public:
    GlStateGuard();
    ~GlStateGuard();
    GlStateGuard(const GlStateGuard&) = delete;
    GlStateGuard& operator=(const GlStateGuard&) = delete;

private:
    int program_ = 0;
    int vao_ = 0;
    int blendSrcRgb_ = 0, blendDstRgb_ = 0, blendSrcA_ = 0, blendDstA_ = 0;
    int polygonModeX_ = 0;
    int viewport_[4] = {0, 0, 0, 0};
    bool blend_ = false, depthTest_ = false, cullFace_ = false, scissorTest_ = false;
    bool msaa_ = false, polyOffsetFill_ = false;
    int scissorBox_[4] = {0, 0, 0, 0};
};

} // namespace gs::ui
