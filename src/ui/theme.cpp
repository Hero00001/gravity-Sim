#include "ui/theme.hpp"
#include <imgui.h>

namespace gs::ui {

void ObservatoryTheme::applyImGuiStyle() const {
    ImGuiStyle& s = ImGui::GetStyle();
    s.WindowRounding = 4.0f;
    s.FrameRounding = 3.0f;
    s.PopupRounding = 3.0f;
    s.ScrollbarRounding = 3.0f;
    s.TabRounding = 3.0f;
    s.WindowBorderSize = 1.0f;
    s.FrameBorderSize = 0.0f;
    s.ItemSpacing = ImVec2(8.0f, 6.0f);
    s.WindowPadding = ImVec2(12.0f, 10.0f);

    ImVec4* c = s.Colors;
    // Every panel surface stays at or below the 0.6 alpha ceiling so the scene reads
    // through the instrument panels instead of being covered by them.
    c[ImGuiCol_WindowBg] = ImVec4(panelBg.r, panelBg.g, panelBg.b, panelAlpha);
    c[ImGuiCol_PopupBg] = ImVec4(panelBg.r, panelBg.g, panelBg.b, panelAlpha);
    c[ImGuiCol_Border] = ImVec4(0.24f, 0.27f, 0.36f, 0.55f);
    c[ImGuiCol_Text] = ImVec4(textPrimary().x, textPrimary().y, textPrimary().z, 1.0f);
    c[ImGuiCol_TextDisabled] = ImVec4(textDim().x, textDim().y, textDim().z, 1.0f);
    c[ImGuiCol_FrameBg] = ImVec4(0.12f, 0.15f, 0.22f, 0.60f);
    c[ImGuiCol_FrameBgHovered] = ImVec4(0.17f, 0.20f, 0.29f, 0.60f);
    c[ImGuiCol_FrameBgActive] = ImVec4(0.21f, 0.24f, 0.34f, 0.60f);
    c[ImGuiCol_TitleBg] = ImVec4(0.06f, 0.08f, 0.12f, 0.55f);
    c[ImGuiCol_TitleBgActive] = ImVec4(0.09f, 0.11f, 0.18f, panelAlpha);
    c[ImGuiCol_Header] = ImVec4(0.16f, 0.19f, 0.28f, 0.55f);
    c[ImGuiCol_HeaderHovered] = ImVec4(0.22f, 0.25f, 0.35f, 0.60f);
    c[ImGuiCol_HeaderActive] = ImVec4(0.26f, 0.30f, 0.40f, 0.60f);
    c[ImGuiCol_Button] = ImVec4(0.14f, 0.17f, 0.25f, 0.60f);
    c[ImGuiCol_ButtonHovered] = ImVec4(0.22f, 0.26f, 0.38f, 0.60f);
    c[ImGuiCol_ButtonActive] = ImVec4(annotationViolet.r, annotationViolet.g, annotationViolet.b, 0.45f);
    c[ImGuiCol_SliderGrab] = ImVec4(annotationViolet.r, annotationViolet.g, annotationViolet.b, 0.75f);
    c[ImGuiCol_Tab] = ImVec4(0.11f, 0.14f, 0.20f, 0.60f);
    c[ImGuiCol_TabHovered] = ImVec4(annotationViolet.r, annotationViolet.g, annotationViolet.b, 0.45f);
    c[ImGuiCol_TabSelected] = ImVec4(annotationViolet.r, annotationViolet.g, annotationViolet.b, 0.30f);
    c[ImGuiCol_PlotLines] = ImVec4(annotationViolet.r, annotationViolet.g, annotationViolet.b, 1.0f);
}

} // namespace gs::ui
