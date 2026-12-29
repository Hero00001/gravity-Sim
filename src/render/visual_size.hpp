#pragma once

#include <algorithm>
#include <cmath>

namespace gs::render {

// Screen-space sizing for honestly scaled bodies. Pure math with no OpenGL, so the
// renderer's dot-vs-sphere decision and the minimum-size clamps are unit-testable
// without a GL context.
//
// The visual floor in physics/world.hpp keeps real planets from being literally
// invisible at astronomical zoom, but it is kept small enough that a displayed disc
// can never cover another body's position. Many bodies therefore still project to
// less than a couple of pixels, and the renderer draws those as screen-space dots
// instead of inflated spheres; zooming in smoothly crosses the threshold into the
// real sphere mesh.

// Screen pixels covered by one world-unit at the given view distance (perspective,
// vertical field of view).
inline double pixelsPerWorldUnit(double cameraDistanceUnits, double viewportHeightPx,
                                 double fovDegrees) {
    const double d = cameraDistanceUnits > 1e-9 ? cameraDistanceUnits : 1e-9;
    const double halfFov = fovDegrees * 0.5 * (3.14159265358979323846 / 180.0);
    return (0.5 * viewportHeightPx) / (d * std::tan(halfFov));
}

// Projected screen radius (pixels) of a sphere of the given world-units radius.
inline double projectedRadiusPixels(double cameraDistanceUnits, double displayRadiusUnits,
                                    double viewportHeightPx, double fovDegrees) {
    const double r = std::max(displayRadiusUnits, 0.0);
    return r * pixelsPerWorldUnit(cameraDistanceUnits, viewportHeightPx, fovDegrees);
}

// Inverse of projectedRadiusPixels: the world-units radius that projects to the
// given pixel radius. Used to keep small features (dot halos, selection rings)
// visible with a minimum on-screen size.
inline double worldUnitsForPixelRadius(double pixelRadius, double cameraDistanceUnits,
                                       double viewportHeightPx, double fovDegrees) {
    return pixelRadius / pixelsPerWorldUnit(cameraDistanceUnits, viewportHeightPx, fovDegrees);
}

// A body whose projected radius falls below this renders as a GL point rather than
// a sphere mesh. Above it, the real sphere takes over. The threshold is generous on
// purpose: at solar-system zoom every real planet is sub-pixel, and a small marker
// drawn at the body's exact position reads better than an invisible speck.
inline constexpr double kDotThresholdPx = 3.0;
// GL point size used on the dot path: a round, body-coloured marker at the body's
// exact projected position. Markers never inflate with mass the way the old visual
// floor did, so they cannot cover a neighbouring body's position at honest scales.
inline constexpr double kDotPointPx = 6.0;
// Smallest on-screen halo for a self-luminous body, so a distant star reads as a
// bright dot with a tight halo instead of either nothing or a giant blob.
inline constexpr double kMinGlowHaloPx = 8.0;
// Smallest selection / hover ring radius on screen.
inline constexpr double kMinRingPx = 6.0;

} // namespace gs::render
