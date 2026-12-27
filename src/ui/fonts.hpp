#pragma once

struct ImFont;

namespace gs::ui {

// Loads IBM Plex Sans / Mono for the UI text and uploads the pre-rendered
// Arabic wordmark PNG as a texture so Arabic shaping is not needed at runtime.
struct FontAtlas {
    ImFont* regular = nullptr;
    ImFont* semibold = nullptr;
    ImFont* mono = nullptr;
    unsigned int wordmarkTex = 0;
    int wordmarkW = 0;
    int wordmarkH = 0;

    bool build(const char* fontDir, const char* wordmarkPngPath);
    void destroy();
};

} // namespace gs::ui
