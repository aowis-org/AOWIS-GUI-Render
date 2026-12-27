#include "map/render/map_globe_native_dem.h"
#include "geo/geo_web_mercator.h"

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <limits>

namespace {
void require(bool condition,const char *description)
{
    if (!condition) { std::fprintf(stderr,"FAIL: %s\n",description); std::exit(1); }
}
}
int main()
{
    MapNativeDemGrid grid;
    grid.geometry={18.000125,12.00025,0.00025,0.0005,3,2};
    grid.dataset=QStringLiteral("copernicus-glo30");
    grid.vertical_datum=MapTerrainVerticalDatum::Egm2008;
    grid.elevations_m={-5.0f,1.25f,100.0f,4.0f,9.0f,10.0f};
    const auto &g=grid.geometry;
    const auto origin=GeoWgs84Ellipsoid::geodeticToEcefD(g.longitude(0),g.latitude(0),0);
    constexpr int zoom=13;
    const MapTerrainTileAddress imagery{zoom,
        quint32(std::floor(GeoWebMercator::lonToTileX(g.longitude(0),zoom))),
        quint32(std::floor(GeoWebMercator::latToTileY(g.latitude(0),zoom)))};
    auto mesh=buildMapGlobeNativeDemMesh(grid,{0,0,3,2},imagery,origin,2.0);
    require(mesh && mesh->vertices.size()==6 && mesh->indices.size()==12,"rectangular mesh built");
    for(int row=0;row<2;++row)
        for(int col=0;col<3;++col)
        {
            const auto idx=std::size_t(row*3+col);
            const auto &v=mesh->vertices[idx];
            const auto ecef=GeoWgs84Ellipsoid::geodeticToEcefD(
                g.longitude(col),g.latitude(row),2.0*grid.elevations_m[idx]);
            require(std::abs(v.x-(ecef.x-origin.x))<1e-4
                 && std::abs(v.y-(ecef.y-origin.y))<1e-4
                 && std::abs(v.z-(ecef.z-origin.z))<1e-4,"native sample position in local ECEF");
            require(std::abs(v.u-(GeoWebMercator::lonToTileX(g.longitude(col),zoom)-imagery.x))<1e-6
                 && std::abs(v.v-(GeoWebMercator::latToTileY(g.latitude(row),zoom)-imagery.y))<1e-6,
                    "imagery UV is independent of native grid spacing");
        }
    // A real z17 imagery tile, inside the native DEM grid rather than
    // aligned at the sample boundaries. The replacement includes skirts,
    // but picking and physics must use only the clipped surface prefix.
    MapNativeDemGrid close_grid;
    close_grid.dataset=grid.dataset;
    close_grid.vertical_datum=grid.vertical_datum;
    close_grid.geometry={17.995,12.005,1.0/3600,1.0/3600,41,41};
    close_grid.elevations_m.assign(close_grid.geometry.sampleCount(),25.f);
    constexpr int close_zoom=17;
    const MapTerrainTileAddress close_tile{close_zoom,
        quint32(std::floor(GeoWebMercator::lonToTileX(18,close_zoom))),
        quint32(std::floor(GeoWebMercator::latToTileY(12,close_zoom)))};
    const auto close=buildMapGlobeNativeDemTile(close_grid,close_tile,origin,1.0);
    require(close && close->surface_index_count>0
        && close->mesh.indices.size()>std::size_t(close->surface_index_count)
        && close->mesh.vertices.size()>std::size_t(close->surface_vertex_count),
        "native imagery tile and skirts");
    for(int i=0;i<close->surface_index_count;++i)
        require(close->mesh.indices[i]<close->surface_vertex_count,"surface indices exclude skirts");
    // All source samples absent: preserve the old complete normalized tile.
    close_grid.elevations_m.assign(close_grid.geometry.sampleCount(),std::numeric_limits<float>::quiet_NaN());
    require(!buildMapGlobeNativeDemTile(close_grid,close_tile,origin,1.0),"no-data fallback");
    // z14 geometry may span more than one 65-sample CPU patch. It must
    // retain the source grid and clip all patches as a single tile.
    constexpr int wide_zoom=14;
    const MapTerrainTileAddress wide_tile{wide_zoom,
        quint32(std::floor(GeoWebMercator::lonToTileX(18,wide_zoom))),
        quint32(std::floor(GeoWebMercator::latToTileY(12,wide_zoom)))};
    const double west=GeoWebMercator::tileXToLon(wide_tile.x,wide_zoom);
    const double east=GeoWebMercator::tileXToLon(double(wide_tile.x)+1,wide_zoom);
    const double north=GeoWebMercator::tileYToLat(wide_tile.y,wide_zoom);
    const double south=GeoWebMercator::tileYToLat(double(wide_tile.y)+1,wide_zoom);
    constexpr double step=1.0/3600;
    const double first_x=std::floor(west/step)-1,first_y=std::floor(-north/step)-1;
    MapNativeDemGrid wide;
    wide.dataset=grid.dataset;
    wide.vertical_datum=grid.vertical_datum;
    wide.geometry={first_x*step,-first_y*step,step,step,
        int(std::ceil(east/step)-first_x)+2,int(std::ceil(-south/step)-first_y)+2};
    require(wide.geometry.columns>65 && wide.geometry.rows>65,"wide native fixture");
    wide.elevations_m.assign(wide.geometry.sampleCount(),25.f);
    auto wide_mesh=buildMapGlobeNativeDemTile(wide,wide_tile,origin,1.0);
    require(wide_mesh && wide_mesh->surface_vertex_count>65*65
        && wide_mesh->mesh.vertices.size()<=65536,"multi-patch native tile");
    for(int i=0;i<wide_mesh->surface_index_count;++i)
        require(wide_mesh->mesh.indices[i]<wide_mesh->surface_vertex_count,"wide tile surface topology");
    std::puts("Native DEM globe projection passed.");
}
