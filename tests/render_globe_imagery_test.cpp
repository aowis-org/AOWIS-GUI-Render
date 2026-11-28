#include "map/bgfx/map_bgfx_globe_imagery.h"
#include <cassert>
#include <cmath>

int main()
{
    const MapBgfx2dImagery::TileId tile{8, 139, 84};
    const MapBgfxGlobeImagery::Source source = MapBgfxGlobeImagery::ancestor(tile, 2);
    assert(source.tile.zoom == 6 && source.tile.x == 34 && source.tile.y == 21);
    assert(std::abs(source.u0 - 0.75) < 1e-8 && std::abs(source.v0) < 1e-8);
    assert(std::abs(source.u1 - 1.0) < 1e-8 && std::abs(source.v1 - 0.25) < 1e-8);
    const float rect[4] = {0.1f, 0.2f, 0.9f, 0.8f};
    float uniform[4] = {};
    MapBgfxGlobeImagery::tileUniform(rect, source, uniform);
    assert(std::abs(uniform[0] - 0.7f) < 1e-6f);
    assert(std::abs(uniform[1] - 0.2f) < 1e-6f);
    assert(std::abs(uniform[2] - 0.2f) < 1e-6f);
    assert(std::abs(uniform[3] - 0.15f) < 1e-6f);
    // Four or more geometry patches can share one atlas tile without
    // overlapping or leaving gaps. Exercise two consecutive SSE splits,
    // a provider-clamped coarser source, and the unrefined case.
    const MapBgfx2dImagery::TileId parent{8, 139, 84};
    for (int delta : {0, 1, 2, 3})
    {
        const int span = 1 << delta;
        for (int y = 0; y < span; ++y)
        {
            for (int x = 0; x < span; ++x)
            {
                const MapBgfx2dImagery::TileId geometry{
                    parent.zoom + delta, parent.x * span + x, parent.y * span + y};
                const int level = MapBgfxGlobeImagery::targetAncestorLevel(geometry, parent.zoom);
                const MapBgfxGlobeImagery::Source target = MapBgfxGlobeImagery::ancestor(geometry, level);
                if (level != delta || !(target.tile == parent)
                    || target.u0 != double(x) / span || target.v0 != double(y) / span
                    || target.u1 != double(x + 1) / span || target.v1 != double(y + 1) / span)
                    return 1;
                float child_uniform[4] = {};
                MapBgfxGlobeImagery::tileUniform(rect, target, child_uniform);
                if (std::abs(child_uniform[0] - (0.1 + 0.8 * x / span)) > 1e-6
                    || std::abs(child_uniform[1] - (0.2 + 0.6 * y / span)) > 1e-6
                    || std::abs(child_uniform[2] - 0.8 / span) > 1e-6
                    || std::abs(child_uniform[3] - 0.6 / span) > 1e-6)
                    return 2;
                const int fallback_level = MapBgfxGlobeImagery::targetAncestorLevel(geometry, parent.zoom - 2);
                const MapBgfxGlobeImagery::Source fallback = MapBgfxGlobeImagery::ancestor(geometry, fallback_level);
                if (fallback_level != delta + 2 || !(fallback.tile == MapBgfxGlobeImagery::ancestor(parent, 2).tile))
                    return 3;
            }
        }
    }
    if (MapBgfxGlobeImagery::targetAncestorLevel(parent, parent.zoom + 1) != 0
        || MapBgfxGlobeImagery::targetAncestorLevel(parent, -1) != parent.zoom)
        return 4;
    return 0;
}
