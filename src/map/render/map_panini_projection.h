#ifndef MAP_PANINI_PROJECTION_H
#define MAP_PANINI_PROJECTION_H

#include <algorithm>
#include <cmath>
#include <utility>

// The Panini projection: a wide view without the stretched edges of the ordinary one.
// The picture is thrown onto a cylinder and seen from `strength` radii behind its
// middle: 0 is the ordinary perspective, 1 the classic Panini. Vertical lines and
// lines towards the middle of the picture stay straight.
//
// The scene itself is drawn in ordinary perspective with a wider view, and that picture
// is bent. The middle stays as large as without it. No Qt, no bgfx.
struct MapPaniniProjection
{
    // Farther to the side an ordinary picture has nearly nothing left for the middle.
    static constexpr double WidestHalfAngle = 70.0 * 3.14159265358979323846 / 180.0;

    double strength = 0.0;
    double screen_x = 1.0; // half extents of the screen on the picture plane, distance 1
    double screen_y = 1.0;
    double source_x = 1.0; // and of the ordinary picture that is needed for it
    double source_y = 1.0;

    // tangent_y: of half the vertical view of the ordinary perspective.
    static MapPaniniProjection make(double tangent_y, double aspect, double strength)
    {
        MapPaniniProjection result;
        result.strength = std::clamp(strength, 0.0, 1.0);
        result.screen_x = std::min(tangent_y * aspect, across(WidestHalfAngle, result.strength));
        // On a very wide screen the view would pass the limit: a little less of it then.
        result.screen_y = result.screen_x / aspect;
        result.source_x = std::tan(angleAt(result.screen_x, result.strength));
        // The corners lie on the same line from the middle in both pictures.
        result.source_y = result.source_x / aspect;
        return result;
    }

    // How much the middle of the ordinary picture is magnified on the screen.
    double magnification() const { return this->source_y / this->screen_y; }

    // Where a point of the screen is in the ordinary picture, both from -1 to 1.
    std::pair<double, double> source(double x, double y) const
    {
        const double plane_x = x * this->screen_x, angle = angleAt(plane_x, this->strength);
        const double cosine = std::cos(angle), scale = (this->strength + 1.0) / (this->strength + cosine);
        return {std::tan(angle) / this->source_x, y * this->screen_y / (scale * cosine) / this->source_y};
    }

private:
    static double across(double angle, double strength)
    {
        return (strength + 1.0) * std::sin(angle) / (strength + std::cos(angle));
    }
    static double angleAt(double plane_x, double strength)
    {
        const double k = plane_x * plane_x / ((strength + 1.0) * (strength + 1.0));
        const double root = k * k * strength * strength - (k + 1.0) * (k * strength * strength - 1.0);
        const double cosine = (-k * strength + std::sqrt(std::max(0.0, root))) / (k + 1.0);
        return std::copysign(std::acos(std::clamp(cosine, -1.0, 1.0)), plane_x);
    }
};

#endif // MAP_PANINI_PROJECTION_H
