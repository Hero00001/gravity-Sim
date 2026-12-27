#include "ui/gl_state.hpp"
#include <GL/glew.h>

namespace gs::ui {

GlStateGuard::GlStateGuard() {
    glGetIntegerv(GL_CURRENT_PROGRAM, &program_);
    glGetIntegerv(GL_VERTEX_ARRAY_BINDING, &vao_);
    glGetIntegerv(GL_BLEND_SRC_RGB, &blendSrcRgb_);
    glGetIntegerv(GL_BLEND_DST_RGB, &blendDstRgb_);
    glGetIntegerv(GL_BLEND_SRC_ALPHA, &blendSrcA_);
    glGetIntegerv(GL_BLEND_DST_ALPHA, &blendDstA_);
    GLint pm[2] = {GL_FILL, GL_FILL};   // GL_POLYGON_MODE returns front and back modes
    glGetIntegerv(GL_POLYGON_MODE, pm);
    polygonModeX_ = pm[0];
    glGetIntegerv(GL_VIEWPORT, viewport_);
    blend_ = glIsEnabled(GL_BLEND) == GL_TRUE;
    depthTest_ = glIsEnabled(GL_DEPTH_TEST) == GL_TRUE;
    cullFace_ = glIsEnabled(GL_CULL_FACE) == GL_TRUE;
    scissorTest_ = glIsEnabled(GL_SCISSOR_TEST) == GL_TRUE;
    msaa_ = glIsEnabled(GL_MULTISAMPLE) == GL_TRUE;
    polyOffsetFill_ = glIsEnabled(GL_POLYGON_OFFSET_FILL) == GL_TRUE;
    glGetIntegerv(GL_SCISSOR_BOX, scissorBox_);
}

GlStateGuard::~GlStateGuard() {
    glUseProgram(GLenum(program_));
    glBindVertexArray(GLuint(vao_));
    glBlendFuncSeparate(GLenum(blendSrcRgb_), GLenum(blendDstRgb_),
                        GLenum(blendSrcA_), GLenum(blendDstA_));
    glPolygonMode(GL_FRONT_AND_BACK, GLenum(polygonModeX_));
    glViewport(viewport_[0], viewport_[1], viewport_[2], viewport_[3]);
    if (blend_) glEnable(GL_BLEND); else glDisable(GL_BLEND);
    if (depthTest_) glEnable(GL_DEPTH_TEST); else glDisable(GL_DEPTH_TEST);
    if (cullFace_) glEnable(GL_CULL_FACE); else glDisable(GL_CULL_FACE);
    if (scissorTest_) glEnable(GL_SCISSOR_TEST); else glDisable(GL_SCISSOR_TEST);
    if (msaa_) glEnable(GL_MULTISAMPLE); else glDisable(GL_MULTISAMPLE);
    if (polyOffsetFill_) glEnable(GL_POLYGON_OFFSET_FILL); else glDisable(GL_POLYGON_OFFSET_FILL);
    glScissor(scissorBox_[0], scissorBox_[1], scissorBox_[2], scissorBox_[3]);
}

} // namespace gs::ui
