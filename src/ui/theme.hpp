#pragma once

#include <glm/glm.hpp>

namespace gs::ui {

// Calibrated instrument look: deep indigo-charcoal space, desaturated film-graded
// bodies, and one rare violet hue reserved for annotations and selection.
class ObservatoryTheme {
public:
    glm::vec4 panelBg{0.071f, 0.086f, 0.137f, 1.0f};
    glm::vec4 annotationViolet{0.725f, 0.651f, 1.000f, 1.0f};
    float panelAlpha = 0.6f;

    void applyImGuiStyle() const;
    glm::vec4 textPrimary() const { return {0.91f, 0.90f, 0.87f, 1.0f}; }
    glm::vec4 textDim() const { return {0.56f, 0.58f, 0.65f, 1.0f}; }
};

} // namespace gs::ui
