#ifndef MAP_BGFX_GROUND_DEPTH_H
#define MAP_BGFX_GROUND_DEPTH_H

#include <algorithm>
#include <array>
#include <cmath>

// Depth of flat screen marks (arrows) that lie on the ground of the globe, so
// that mountains, vehicles and everything else in front hides them. No bgfx.
class MapBgfxGroundDepth
{
public:
    struct Vector
    {
        double x = 0.0;
        double y = 0.0;
        double z = 0.0;
    };

    // How much nearer to the eye something on the ground counts than it is, as
    // a share of its distance. The ground is only as exact as the triangles it
    // is drawn with: without this, it would swallow what lies on it. More at a
    // grazing view, where a small bump hides much. The same in
    // vs_terrain_line.sc.
    static double nearerShare(double distance_m, double sine_of_view)
    {
        const double allowance_m = 0.10 + 0.004 * distance_m;
        return std::min(allowance_m / (std::max(sine_of_view, 0.02) * std::max(distance_m, 0.01)), 0.07);
    }

    MapBgfxGroundDepth() = default;
    // view_projection: by column, as OpenGL; eye relative to the same origin.
    // depth_from_zero: the device's depth is 0 to 1, not -1 to 1.
    MapBgfxGroundDepth(const std::array<float, 16> &view_projection, const Vector &eye, double viewport_width,
                       double viewport_height, bool depth_from_zero)
        : matrix(view_projection), eye(eye), width(std::max(1.0, viewport_width)),
          height(std::max(1.0, viewport_height)), from_zero(depth_from_zero)
    {
    }

    // At a pixel of a mark whose centre is on the ground there. Up is a unit vector.
    float at(const Vector &centre, const Vector &up, double pixel_x, double pixel_y) const
    {
        const Vector across = row(0), down = row(1), deep = row(2), away = row(3);
        const double x = 2.0 * pixel_x / this->width - 1.0, y = 1.0 - 2.0 * pixel_y / this->height;
        // The ray through the pixel, one unit of w long: it is at right angles
        // to both rows below.
        const Vector ray = cross(minus(across, away, x), minus(down, away, y));
        const double unit = dot(ray, away);
        const Vector to_centre{centre.x - this->eye.x, centre.y - this->eye.y, centre.z - this->eye.z};
        const double centre_w = dot(away, to_centre);
        if (!(std::abs(unit) > 0.0) || !(centre_w > 0.0))
            return 1.0f;
        const Vector direction{ray.x / unit, ray.y / unit, ray.z / unit};
        // Where it meets the ground; what stands out behind the centre stays
        // as near as that.
        const double w_on_ground = dot(to_centre, up) / dot(direction, up);
        const double w = w_on_ground > 0.0 ? std::clamp(w_on_ground, 0.7 * centre_w, centre_w) : centre_w;
        const double length = std::sqrt(dot(direction, direction));
        const double sine = std::abs(dot(direction, up)) / length;
        const double nearer_w = w * (1.0 - nearerShare(w * length, sine));
        // Clip z is a linear function of w.
        const double slope = dot(deep, away) / dot(away, away);
        const double offset = double(this->matrix[14]) - slope * double(this->matrix[15]);
        const double depth = slope + offset / nearer_w;
        return float(std::clamp(this->from_zero ? 0.5 * depth + 0.5 : depth, this->from_zero ? 0.0 : -1.0, 1.0));
    }

private:
    Vector row(int index) const
    {
        const std::size_t i = std::size_t(index);
        return {double(this->matrix[i]), double(this->matrix[i + 4]), double(this->matrix[i + 8])};
    }
    static double dot(const Vector &a, const Vector &b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
    static Vector minus(const Vector &a, const Vector &b, double times)
    {
        return {a.x - b.x * times, a.y - b.y * times, a.z - b.z * times};
    }
    static Vector cross(const Vector &a, const Vector &b)
    {
        return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
    }

    std::array<float, 16> matrix{};
    Vector eye;
    double width = 1.0;
    double height = 1.0;
    bool from_zero = false;
};

#endif // MAP_BGFX_GROUND_DEPTH_H
