#include "map/render/map_globe_native_dem.h"
#include "geo/geo_web_mercator.h"

#include <cmath>
#include <cstdio>
#include <cstdlib>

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
    std::puts("Native DEM globe projection passed.");
}
