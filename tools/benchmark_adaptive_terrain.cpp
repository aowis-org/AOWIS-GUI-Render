#include "map/data/map_terrain_tile.h"
#include "map/render/map_terrain_mesh_scheduler.h"
#include "map/render/map_globe_adaptive_mesh.h"
#include "geo/geo_web_mercator.h"
#include "geo/geo_wgs84_ellipsoid.h"

#include <QFile>
#include <QString>
#include <algorithm>
#include <optional>
#include <utility>
#include <chrono>
#include <cstdio>
#include <vector>

// Offline benchmark using the exact production terrain grid builder, not a
// second DEM decoder or a different elevation/coordinate transformation.
int main(int argc, char **argv)
{
    if (argc < 2)
    {
        std::fprintf(stderr,"Usage: %s TILE.aowterrain [TILE.aowterrain ...]\n",argv[0]);
        return 2;
    }
    constexpr double thresholds[] = {0,1,2,4,8,16,32};
    for (int arg=1; arg<argc; ++arg)
    {
        QFile file(QString::fromLocal8Bit(argv[arg]));
        if (!file.open(QIODevice::ReadOnly) || file.size() > 16384)
        {
            std::fprintf(stderr,"Cannot read terrain tile: %s\n",argv[arg]);
            return 1;
        }
        QString error;
        const std::optional<MapTerrainTile> tile=decodeMapTerrainTile(file.readAll(),&error);
        if (!tile || tile->address.zoom > 26)
        {
            std::fprintf(stderr,"Invalid terrain tile: %s (%s)\n",argv[arg],qPrintable(error));
            return 1;
        }
        const int zoom=tile->address.zoom;
        const GeoWgs84Ellipsoid::EcefPositionD origin=GeoWgs84Ellipsoid::geodeticToEcefD(
            GeoWebMercator::tileXToLon(double(tile->address.x)+0.5,zoom),
            GeoWebMercator::tileYToLat(double(tile->address.y)+0.5,zoom),0.0);
        std::printf("\n%s: %s z%d/%u/%u (vertical exaggeration 1)\n",argv[arg],
            qPrintable(tile->dataset),zoom,unsigned(tile->address.x),unsigned(tile->address.y));
        std::puts("geometry_delta,tolerance_m,surface_triangles,skirt_triangles,total_triangles,max_error_m,build_ms");
        // delta=1 is the normal detail reduction: four 32-cell geometry
        // patches cover one 64-cell DEM tile. delta=2 uses sixteen patches.
        for (int delta : {0,1,2})
        {
            const int side=1<<delta;
            const int cells=MapTerrainTileCellCount/side;
            std::vector<std::vector<MapGlobeAdaptiveMesh::Point>> patches;
            for (int y=0;y<side;++y)
                for (int x=0;x<side;++x)
                {
                    MapTerrainMeshRequest request;
                    request.terrain_tile=*tile;
                    request.terrain_available=true;
                    request.terrain_zoom=zoom;
                    request.imagery_zoom=zoom+delta;
                    request.tile_x=int(tile->address.x)*side+x;
                    request.virtual_x=request.tile_x;
                    request.y=int(tile->address.y)*side+y;
                    request.globe_render_origin_x=origin.x;
                    request.globe_render_origin_y=origin.y;
                    request.globe_render_origin_z=origin.z;
                    const MapTerrainMeshResult mesh=buildTerrainMeshResult(request);
                    if (mesh.cell_count!=cells || mesh.vertices.size()!=mapGlobeTileVertexCount(cells))
                    {
                        std::fprintf(stderr,"Unexpected terrain mesh size\n");
                        return 1;
                    }
                    std::vector<MapGlobeAdaptiveMesh::Point> points;
                    points.reserve(mapGlobeTileGridVertexCount(cells));
                    for (int i=0;i<mapGlobeTileGridVertexCount(cells);++i)
                    {
                        const MapTerrainMeshVertex &p=mesh.vertices.at(i);
                        points.push_back({p.x,p.y,p.z});
                    }
                    patches.push_back(std::move(points));
                }
            for (double tolerance : thresholds)
            {
                std::size_t triangles=0;
                double max_error=0;
                const std::chrono::steady_clock::time_point start=std::chrono::steady_clock::now();
                for (const std::vector<MapGlobeAdaptiveMesh::Point> &points:patches)
                {
                    const MapGlobeAdaptiveMesh::Result mesh=MapGlobeAdaptiveMesh::build(cells,points,tolerance);
                    if (!mesh.valid) { std::fprintf(stderr,"Adaptive meshing failed\n"); return 1; }
                    triangles+=mesh.indices.size()/3;
                    max_error=std::max(max_error,mesh.maximum_error_m);
                }
                const double elapsed=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-start).count();
                const std::size_t skirts=std::size_t(side)*side*8*cells;
                std::printf("%d,%.1f,%zu,%zu,%zu,%.6f,%.3f\n",delta,tolerance,triangles,skirts,triangles+skirts,max_error,elapsed);
            }
        }
    }
}
