#ifndef MAP_BGFX_TERRAIN_LINES_H
#define MAP_BGFX_TERRAIN_LINES_H

#include <cstddef>
#include <cstdint>
#include <vector>

// Many polylines on the ground, such as rivers, for the 2D map and the globe.
// The graphics card keeps them: moving the camera or changing the style
// uploads nothing. Fill it once and never change it again; other lines are
// another object. Drawn with MapBgfxHudCanvas::terrainLines().
class MapBgfxTerrainLines
{
public:
    struct Point
    {
        double longitude = 0.0;
        double latitude = 0.0;
        // In logical pixels, before MapBgfxTerrainLineStyle::width_scale.
        float width = 1.0f;
        // Has the style's edge.
        bool edge = true;
    };

    // Lines of fewer than two points are left out.
    void add(const std::vector<Point> &line)
    {
        if (line.size() < 2)
            return;
        this->all_points.insert(this->all_points.end(), line.cbegin(), line.cend());
        this->line_ends.push_back(this->all_points.size());
    }

    // Of all lines, one after the other.
    const std::vector<Point> &points() const { return this->all_points; }
    // Where each line ends in points(): the first of the next one.
    const std::vector<std::size_t> &ends() const { return this->line_ends; }

private:
    std::vector<Point> all_points;
    std::vector<std::size_t> line_ends;
};

struct MapBgfxTerrainLineStyle
{
    double width_scale = 1.0;
    // 0xAARRGGBB, not premultiplied.
    std::uint32_t color = 0xff000000;
    // Below all lines, wider than them by this in total, in logical pixels.
    double edge_width = 0.0;
    std::uint32_t edge_color = 0;
};

#endif // MAP_BGFX_TERRAIN_LINES_H
