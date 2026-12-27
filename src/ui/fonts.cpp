#include "ui/fonts.hpp"
#include "core/logger.hpp"

#define STB_IMAGE_IMPLEMENTATION
#include <stb_image.h>

#include <imgui.h>
#include <GL/glew.h>
#include <string>

namespace gs::ui {

bool FontAtlas::build(const char* fontDir, const char* wordmarkPngPath) {
    ImGuiIO& io = ImGui::GetIO();
    const std::string dir(fontDir ? fontDir : "");
    // Latin-1 plus Greek letters (θ, π) and en/em dashes. Static storage so the range
    // stays valid when the atlas is baked on the first frame.
    static const ImWchar kGlyphRanges[] = {
        0x0020, 0x00FF,
        0x0370, 0x03FF,
        0x2013, 0x2014,
        0
    };
    regular = io.Fonts->AddFontFromFileTTF((dir + "/IBMPlexSans-Regular.ttf").c_str(), 18.0f, nullptr, kGlyphRanges);
    semibold = io.Fonts->AddFontFromFileTTF((dir + "/IBMPlexSans-SemiBold.ttf").c_str(), 19.0f, nullptr, kGlyphRanges);
    mono = io.Fonts->AddFontFromFileTTF((dir + "/IBMPlexMono-Regular.ttf").c_str(), 16.0f, nullptr, kGlyphRanges);
    if (!regular || !semibold || !mono) {
        GS_LOG_ERROR("failed to load IBM Plex fonts from '" << dir << "'");
        regular = io.Fonts->AddFontDefault();
        semibold = regular;
        mono = regular;
        return false;
    }

    int w = 0, h = 0, channels = 0;
    stbi_uc* pixels = stbi_load(wordmarkPngPath, &w, &h, &channels, 4);
    if (!pixels) {
        GS_LOG_ERROR("failed to load wordmark image '" << wordmarkPngPath << "'");
        return false;
    }
    GLuint tex = 0;
    glGenTextures(1, &tex);
    glBindTexture(GL_TEXTURE_2D, tex);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA8, w, h, 0, GL_RGBA, GL_UNSIGNED_BYTE, pixels);
    glBindTexture(GL_TEXTURE_2D, 0);
    stbi_image_free(pixels);

    wordmarkTex = static_cast<unsigned int>(tex);
    wordmarkW = w;
    wordmarkH = h;
    return true;
}

void FontAtlas::destroy() {
    if (wordmarkTex != 0) {
        GLuint tex = static_cast<GLuint>(wordmarkTex);
        glDeleteTextures(1, &tex);
        wordmarkTex = 0;
    }
}

} // namespace gs::ui
