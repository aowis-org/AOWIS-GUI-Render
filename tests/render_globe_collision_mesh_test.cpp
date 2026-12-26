#include "map/render/map_globe_collision_mesh.h"
#include "map/render/map_globe_adaptive_mesh.h"
#include "map/render/map_globe_tile_topology.h"

#include <algorithm>
#include <cmath>
#include <iostream>
#include <limits>

#define CHECK(condition) do { if (!(condition)) { \
    std::cerr << "Globe collision mesh test failed at line " << __LINE__ << ": " << #condition << '\n'; \
    return 1; \
} } while (false)

using Vector = aowis::physics::Vector;

namespace
{
bool near(Vector a, Vector b, double tolerance = 0.0001)
{
    return std::hypot(a.x-b.x, a.y-b.y, a.z-b.z) < tolerance;
}

Vector absoluteVertex(const MapGlobeCollisionMesh &mesh, std::size_t index)
{
    const Vector &v = mesh.vertices.at(index);
    return {mesh.origin.x + v.x, mesh.origin.y + v.y, mesh.origin.z + v.z};
}

bool facesUp(const MapGlobeCollisionMesh &mesh)
{
    for (std::size_t i = 0; i < mesh.indices.size(); i += 3)
    {
        const Vector &a = mesh.vertices.at(mesh.indices[i]);
        const Vector &b = mesh.vertices.at(mesh.indices[i+1]);
        const Vector &c = mesh.vertices.at(mesh.indices[i+2]);
        if ((b.z-a.z)*(c.x-a.x) - (b.x-a.x)*(c.z-a.z) <= 0.0)
            return false;
    }
    return true;
}
}

int main()
{
    const Vector origin{6378137.0, 0, 0};
    const auto equator = MapGlobePhysicsFrame::fromEcefOrigin(origin, 0.0, 0.0);
    CHECK(equator);
    CHECK(near(equator->toLocal(origin), {}));
    CHECK(near(equator->projectDirection({0,1,0}), {1,0,0}));
    CHECK(near(equator->projectDirection({1,0,0}), {0,1,0}));
    CHECK(near(equator->projectDirection({0,0,-1}), {0,0,1}));
    CHECK(near(equator->toLocal({origin.x + 0.0123, 0.0345, -0.0567}),
               {0.0345,0.0123,0.0567}, 1e-8));
    CHECK(!MapGlobePhysicsFrame::fromEcefOrigin(origin, 0, 91));
    CHECK(!MapGlobePhysicsFrame::fromEcefOrigin(origin, std::numeric_limits<double>::quiet_NaN(), 0));

    // The local frame must remain stable at high latitude and across the
    // antimeridian, independently of a render-origin rebase.
    const Vector polar_origin{-1111164, 20, 6259543};
    const auto west = MapGlobePhysicsFrame::fromEcefOrigin(polar_origin, -180.0, 80.0);
    const auto east = MapGlobePhysicsFrame::fromEcefOrigin(polar_origin, 180.0, 80.0);
    CHECK(west && east);
    const Vector point{2.25, 0.35, -1.75};
    CHECK(near(west->toLocal(west->toEcef(point)), point, 1e-8));
    CHECK(near(east->toLocal(west->toEcef(point)), point, 1e-8));

    // Real shared regular topology, including a visual skirt. A sloping
    // plane in the local physics frame is represented in render coordinates.
    constexpr int cells = 4;
    const int grid_count = mapGlobeTileGridVertexCount(cells);
    const int surface_count = mapGlobeTileGridIndexCount(cells);
    std::vector<MapGlobeSurfaceVertex> vertices;
    std::vector<MapGlobeAdaptiveMesh::Point> adaptive_points;
    const Vector render_origin{origin.x - 100, -200, 300};
    for (int row = 0; row <= cells; ++row)
    {
        for (int col = 0; col <= cells; ++col)
        {
            const Vector local{20.0 + col*3.0, 7.0 + row*0.5 + col*0.25, 40.0 + row*4.0};
            const Vector ecef = equator->toEcef(local);
            const MapGlobeSurfaceVertex v{float(ecef.x-render_origin.x),
                                         float(ecef.y-render_origin.y),
                                         float(ecef.z-render_origin.z), 0, 0, {}};
            vertices.push_back(v);
            adaptive_points.push_back({v.x, v.y, v.z});
        }
    }
    vertices.resize(mapGlobeTileVertexCount(cells),
                    MapGlobeSurfaceVertex{std::numeric_limits<float>::quiet_NaN(),0,0,0,0,{}});
    const QVector<quint16> &regular = mapGlobeTileIndices(cells);
    const auto grid = std::span(vertices.data(), std::size_t(grid_count));
    const auto regular_surface = std::span(regular.constData(), std::size_t(surface_count));
    const auto mesh = mapGlobeBuildCollisionMesh(*equator, render_origin, grid, regular_surface);
    CHECK(mesh);
    CHECK(mesh->vertices.size() == std::size_t(grid_count));
    CHECK(mesh->indices.size() == std::size_t(surface_count));
    CHECK(std::equal(mesh->indices.begin(), mesh->indices.end(), regular_surface.begin()));
    CHECK(near(mesh->origin, {20,7,40}));
    CHECK(near(mesh->vertices.front(), {}));
    CHECK(near(absoluteVertex(*mesh, grid_count-1), {32,10,56}));
    CHECK(facesUp(*mesh));

    // Actual adaptive triangulation must survive unchanged, rather than
    // silently reverting to the regular grid.
    const auto adaptive = MapGlobeAdaptiveMesh::build(cells, adaptive_points, 0.1);
    CHECK(adaptive.valid && adaptive.indices.size() < regular_surface.size());
    const auto reduced = mapGlobeBuildCollisionMesh(*equator, render_origin, grid, adaptive.indices);
    CHECK(reduced);
    CHECK(std::equal(reduced->indices.begin(), reduced->indices.end(), adaptive.indices.begin(),
                     adaptive.indices.end()));
    CHECK(facesUp(*reduced));

    const Vector rebased_origin{render_origin.x + 16, render_origin.y - 32, render_origin.z + 64};
    std::vector<MapGlobeSurfaceVertex> rebased(vertices.begin(), vertices.begin() + grid_count);
    for (MapGlobeSurfaceVertex &v : rebased) { v.x -= 16; v.y += 32; v.z -= 64; }
    const auto rebased_mesh = mapGlobeBuildCollisionMesh(*equator, rebased_origin, rebased, regular_surface);
    CHECK(rebased_mesh);
    for (int i = 0; i < grid_count; ++i)
        CHECK(near(absoluteVertex(*mesh, i), absoluteVertex(*rebased_mesh, i), 1e-8));

    // Winding correction, malformed indices, skirt references, non-finite
    // data, and collapsed triangles.
    const std::uint16_t reversed[]{0,1,cells+1};
    const auto flipped = mapGlobeBuildCollisionMesh(*equator, render_origin, grid, reversed);
    CHECK(flipped && facesUp(*flipped));
    const std::uint16_t invalid[]{0,1,std::uint16_t(grid_count)};
    const std::uint16_t duplicate[]{0,0,1};
    CHECK(!mapGlobeBuildCollisionMesh(*equator, render_origin, grid, invalid));
    CHECK(!mapGlobeBuildCollisionMesh(*equator, render_origin, grid, duplicate));
    CHECK(!mapGlobeBuildCollisionMesh(*equator, render_origin, grid, regular_surface.first(2)));
    CHECK(!mapGlobeBuildCollisionMesh(*equator, render_origin, grid,
                                     std::span(regular.constData(), std::size_t(regular.size()))));
    CHECK(!mapGlobeBuildCollisionMesh(*equator, {}, grid, regular_surface));
    rebased[1] = rebased[0];
    CHECK(!mapGlobeBuildCollisionMesh(*equator, rebased_origin, rebased, regular_surface));
    rebased[1].x = std::numeric_limits<float>::quiet_NaN();
    CHECK(!mapGlobeBuildCollisionMesh(*equator, rebased_origin, rebased, regular_surface));
    return 0;
}
