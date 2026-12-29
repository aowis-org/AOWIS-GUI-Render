#ifndef MAP_GLOBE_COLLISION_MESH_H
#define MAP_GLOBE_COLLISION_MESH_H

#include "map/render/map_globe_surface_vertex.h"
#include "physics/physics_world.h"

#include <cmath>
#include <cstdint>
#include <numbers>
#include <optional>
#include <span>
#include <vector>

// A fixed, right-handed local metric frame for a physics world:
// X east, Y up, Z south. Its ECEF anchor is independent of the renderer's
// moving origin. Use GeoWgs84Ellipsoid::geodeticToEcefD for the anchor.
class MapGlobePhysicsFrame
{
public:
    using Vector = aowis::physics::Vector;

    static std::optional<MapGlobePhysicsFrame> fromEcefOrigin(
        Vector origin, double lon_deg, double lat_deg)
    {
        if (!finite(origin) || !std::isfinite(lon_deg) ||
            !std::isfinite(lat_deg) || std::abs(lat_deg) > 90.0)
            return std::nullopt;

        const double lon = std::remainder(lon_deg, 360.0) * std::numbers::pi / 180.0;
        const double lat = lat_deg * std::numbers::pi / 180.0;
        const double slon = std::sin(lon), clon = std::cos(lon);
        const double slat = std::sin(lat), clat = std::cos(lat);

        MapGlobePhysicsFrame frame;
        frame.origin = origin;
        frame.east = {-slon, clon, 0.0};
        frame.up = {clat * clon, clat * slon, slat};
        frame.south = {slat * clon, slat * slon, -clat};
        return frame;
    }

    Vector projectDirection(Vector ecef_delta) const
    {
        return {dot(ecef_delta, this->east), dot(ecef_delta, this->up),
                dot(ecef_delta, this->south)};
    }

    Vector toLocal(Vector ecef) const
    {
        return projectDirection({ecef.x - this->origin.x, ecef.y - this->origin.y,
                                 ecef.z - this->origin.z});
    }

    Vector toEcefDirection(Vector local) const
    {
        return {
            this->east.x * local.x + this->up.x * local.y + this->south.x * local.z,
            this->east.y * local.x + this->up.y * local.y + this->south.y * local.z,
            this->east.z * local.x + this->up.z * local.y + this->south.z * local.z
        };
    }

    Vector toEcef(Vector local) const
    {
        const Vector delta = toEcefDirection(local);
        return {this->origin.x + delta.x, this->origin.y + delta.y, this->origin.z + delta.z};
    }

    // Subtract the Earth-scale origins in double before adding the retained
    // vertex's small render-relative offset.
    Vector renderRelativeToLocal(Vector render_origin, Vector relative) const
    {
        return projectDirection({(render_origin.x - this->origin.x) + relative.x,
                                 (render_origin.y - this->origin.y) + relative.y,
                                 (render_origin.z - this->origin.z) + relative.z});
    }

private:
    MapGlobePhysicsFrame() = default;
    static bool finite(Vector v)
    {
        return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z);
    }
    static double dot(Vector a, Vector b) { return a.x*b.x + a.y*b.y + a.z*b.z; }

    Vector origin;
    Vector east;
    Vector up;
    Vector south;
};

struct MapGlobeCollisionMesh
{
    // Body origin in the fixed physics frame; vertices are relative to it.
    aowis::physics::Vector origin;
    std::vector<aowis::physics::Vector> vertices;
    std::vector<std::uint32_t> indices;
};

// The caller selects just the retained grid vertices and surface index
// prefix (regular or adaptive), never the visual skirts. No DEM resampling
// or vertical exaggeration is applied here: those are already in vertices.
// Returns no mesh for malformed ranges, degenerate triangles or geometry
// outside the existing physics world's coordinate range.
inline std::optional<MapGlobeCollisionMesh> mapGlobeBuildCollisionMesh(
    const MapGlobePhysicsFrame &frame,
    aowis::physics::Vector render_origin,
    std::span<const MapGlobeSurfaceVertex> grid_vertices,
    std::span<const std::uint16_t> surface_indices)
{
    using Vector = aowis::physics::Vector;
    bool (*const valid)(Vector) = [](Vector v) {
        return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z)
            && std::abs(v.x) < 1e6 && std::abs(v.y) < 1e6 && std::abs(v.z) < 1e6;
    };
    if (grid_vertices.size() < 3 || grid_vertices.size() > 65536 ||
        surface_indices.empty() || surface_indices.size() % 3 != 0)
        return std::nullopt;

    const MapGlobeSurfaceVertex &anchor = grid_vertices.front();
    MapGlobeCollisionMesh mesh;
    mesh.origin = frame.renderRelativeToLocal(render_origin, {anchor.x, anchor.y, anchor.z});
    if (!valid(mesh.origin))
        return std::nullopt;

    mesh.vertices.reserve(grid_vertices.size());
    for (const MapGlobeSurfaceVertex &vertex : grid_vertices)
    {
        const Vector local = frame.projectDirection({
            double(vertex.x) - double(anchor.x),
            double(vertex.y) - double(anchor.y),
            double(vertex.z) - double(anchor.z)
        });
        if (!valid(local) || !valid({mesh.origin.x + local.x, mesh.origin.y + local.y,
                                      mesh.origin.z + local.z}))
            return std::nullopt;
        mesh.vertices.push_back(local);
    }

    mesh.indices.reserve(surface_indices.size());
    for (std::size_t i = 0; i < surface_indices.size(); i += 3)
    {
        const std::uint32_t a = surface_indices[i], b = surface_indices[i+1],
                            c = surface_indices[i+2];
        if (a >= mesh.vertices.size() || b >= mesh.vertices.size() || c >= mesh.vertices.size()
            || a == b || b == c || a == c)
            return std::nullopt;
        const Vector &p = mesh.vertices[a], &q = mesh.vertices[b], &r = mesh.vertices[c];
        // Jolt mesh triangles are one-sided. Normal Y must face up.
        const double normal_y = (q.z - p.z)*(r.x - p.x) - (q.x - p.x)*(r.z - p.z);
        if (!std::isfinite(normal_y) || std::abs(normal_y) < 1e-6)
            return std::nullopt;
        mesh.indices.push_back(a);
        mesh.indices.push_back(normal_y > 0.0 ? b : c);
        mesh.indices.push_back(normal_y > 0.0 ? c : b);
    }
    return mesh;
}

#endif // MAP_GLOBE_COLLISION_MESH_H
