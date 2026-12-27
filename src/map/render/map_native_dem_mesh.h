#ifndef MAP_NATIVE_DEM_MESH_H
#define MAP_NATIVE_DEM_MESH_H

#include "map/data/map_native_dem_geometry.h"
#include "map/render/map_globe_surface_vertex.h"

#include <algorithm>
#include <cstdint>
#include <optional>
#include <span>
#include <vector>

// An inclusive rectangular subsection of a provider window, in native sample
// indices. Adjacent patches share an entire edge (not half a cell).
struct MapNativeDemPatch
{
    static constexpr int MaximumSamplesPerAxis = 65;
    int first_column = 0;
    int first_row = 0;
    int columns = 0;
    int rows = 0;

    bool valid(const MapNativeDemGeometry &geometry) const
    {
        return geometry.valid()
            && columns >= 2 && columns <= MaximumSamplesPerAxis
            && rows >= 2 && rows <= MaximumSamplesPerAxis
            && first_column >= 0 && first_column <= geometry.columns - columns
            && first_row >= 0 && first_row <= geometry.rows - rows;
    }
};

// Bounded regular patches keep the existing Render 16-bit vertex indexing.
// No resampling, no duplicated samples except the shared edge. Non-square
// original DEM spacing and dimensions are preserved.
inline std::vector<MapNativeDemPatch> mapNativeDemPatches(const MapNativeDemGeometry &geometry)
{
    std::vector<MapNativeDemPatch> patches;
    if (!geometry.valid()) return patches;
    constexpr int stride = MapNativeDemPatch::MaximumSamplesPerAxis - 1;
    for (int row = 0; row + 1 < geometry.rows; row += stride)
        for (int col = 0; col + 1 < geometry.columns; col += stride)
            patches.push_back({col, row, std::min(stride + 1, geometry.columns - col),
                                        std::min(stride + 1, geometry.rows - row)});
    return patches;
}

struct MapNativeDemMesh
{
    std::vector<MapGlobeSurfaceVertex> vertices;
    // Same outward winding / diagonal as mapGlobeTileIndices().
    std::vector<std::uint16_t> indices;
    // Populated by tile clipping: original DEM triangle edges only.
    std::vector<std::uint16_t> wire_indices;
};

struct MapNativeDemPosition { double x, y, z; };
struct MapNativeDemUv { float u, v; };

// Geodetic -> render-relative ECEF and imagery UVs are supplied by the
// existing globe projection code. Keeping this topology builder independent
// of Qt/bgfx lets it be tested without initializing a renderer.
template<class Project, class Texture>
std::optional<MapNativeDemMesh> buildMapNativeDemMesh(
    const MapNativeDemGeometry &geometry, std::span<const float> elevations,
    const MapNativeDemPatch &patch, Project project, Texture texture)
{
    if (!patch.valid(geometry) || elevations.size() != geometry.sampleCount())
        return std::nullopt;
    MapNativeDemMesh mesh;
    mesh.vertices.resize(std::size_t(patch.columns * patch.rows));
    mesh.indices.reserve(std::size_t((patch.columns-1)*(patch.rows-1)*6));

    const auto valid = [&](int col, int row) {
        return col >= 0 && col < geometry.columns && row >= 0 && row < geometry.rows
            && std::isfinite(elevations[std::size_t(row)*geometry.columns+col]);
    };
    const auto position = [&](int col, int row) {
        return project(geometry.longitude(col), geometry.latitude(row),
                       elevations[std::size_t(row)*geometry.columns+col]);
    };
    const auto delta = [](MapNativeDemPosition a, MapNativeDemPosition b) {
        return MapNativeDemPosition{a.x-b.x,a.y-b.y,a.z-b.z};
    };
    for (int row=0; row<patch.rows; ++row)
        for (int col=0; col<patch.columns; ++col)
        {
            const int c=patch.first_column+col, r=patch.first_row+row;
            if (!valid(c,r)) continue; // never referenced by a triangle
            const auto p=position(c,r);
            const auto uv=texture(geometry.longitude(c),geometry.latitude(r));
            auto &vertex=mesh.vertices[std::size_t(row)*patch.columns+col];
            vertex={float(p.x),float(p.y),float(p.z),uv.u,uv.v,{}};
            // Normals use neighboring samples from the full decoded window,
            // not just this patch, so shared patch edges agree exactly.
            const auto east=delta(valid(c+1,r)?position(c+1,r):p,
                                  valid(c-1,r)?position(c-1,r):p);
            const auto north=delta(valid(c,r-1)?position(c,r-1):p,
                                   valid(c,r+1)?position(c,r+1):p);
            double nx=east.y*north.z-east.z*north.y;
            double ny=east.z*north.x-east.x*north.z;
            double nz=east.x*north.y-east.y*north.x;
            if (!(nx*nx+ny*ny+nz*nz>0))
            {
                // Isolated/no-data edge: geodetic up, not an invented height.
                const auto up=delta(project(geometry.longitude(c),geometry.latitude(r),
                              double(elevations[std::size_t(r)*geometry.columns+c])+1),p);
                nx=up.x; ny=up.y; nz=up.z;
            }
            vertex.normal=mapGlobePackNormal(nx,ny,nz);
        }
    for (int row=0; row+1<patch.rows; ++row)
        for (int col=0; col+1<patch.columns; ++col)
        {
            const int c=patch.first_column+col, r=patch.first_row+row;
            const auto a=std::uint16_t(row*patch.columns+col);
            const auto b=std::uint16_t(a+1);
            const auto d=std::uint16_t(a+patch.columns);
            const auto e=std::uint16_t(d+1);
            if (valid(c,r)&&valid(c,r+1)&&valid(c+1,r))
                mesh.indices.insert(mesh.indices.end(),{a,d,b});
            if (valid(c+1,r)&&valid(c,r+1)&&valid(c+1,r+1))
                mesh.indices.insert(mesh.indices.end(),{b,d,e});
        }
    return mesh;
}

#endif
