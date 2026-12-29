#include "map/render/map_globe_native_dem.h"

#include "geo/geo_web_mercator.h"
#include "map/render/map_globe_vertical_transform.h"
#include "map/render/map_native_dem_tile_clip.h"
#include "map/render/map_globe_tile_topology.h"
#include <functional>
#include <utility>

namespace
{
// The skirt vertex below a surface vertex, towards the Earth's centre.
MapGlobeSurfaceVertex loweredBy(MapGlobeSurfaceVertex v,
                                const GeoWgs84Ellipsoid::EcefPositionD &origin, double depth)
{
    const double x=origin.x+v.x,y=origin.y+v.y,z=origin.z+v.z;
    const double length=std::sqrt(x*x+y*y+z*z);
    if(length>0) {v.x=float(v.x-x/length*depth);v.y=float(v.y-y/length*depth);v.z=float(v.z-z/length*depth);}
    return v;
}
}

std::optional<MapNativeDemMesh> buildMapGlobeNativeDemMesh(
    const MapNativeDemGrid &grid, const MapNativeDemPatch &patch,
    const MapTerrainTileAddress &imagery,
    const GeoWgs84Ellipsoid::EcefPositionD &render_origin,
    double vertical_exaggeration)
{
    if (!isValidMapTerrainTileAddress(imagery)
        || !std::isfinite(render_origin.x) || !std::isfinite(render_origin.y)
        || !std::isfinite(render_origin.z))
        return std::nullopt;

    // Same datum treatment as the existing globe renderer. The native
    // vertical datum is retained in grid metadata; this is not a geoid
    // conversion.
    const MapGlobeVerticalTransform vertical(vertical_exaggeration);
    const std::function<MapNativeDemPosition(double, double, double)> project = [&](double longitude, double latitude, double elevation) {
        const GeoWgs84Ellipsoid::EcefPositionD ecef = GeoWgs84Ellipsoid::geodeticToEcefD(
            longitude, latitude, vertical.terrainHeightM(elevation));
        return MapNativeDemPosition{ecef.x-render_origin.x, ecef.y-render_origin.y,
                                    ecef.z-render_origin.z};
    };
    const std::function<MapNativeDemUv(double, double)> texture = [&](double longitude, double latitude) {
        return MapNativeDemUv{float(GeoWebMercator::lonToTileX(longitude,imagery.zoom)-imagery.x),
                              float(GeoWebMercator::latToTileY(latitude,imagery.zoom)-imagery.y)};
    };
    return buildMapNativeDemMesh(grid.geometry, grid.elevations_m, patch, project, texture);
}

std::optional<MapGlobeNativeDemTileMesh> buildMapGlobeNativeDemTile(
    const MapNativeDemGrid &grid, const MapTerrainTileAddress &tile,
    const GeoWgs84Ellipsoid::EcefPositionD &origin, double vertical_exaggeration)
{
    const MapNativeDemGeometry &g=grid.geometry;
    if(!g.valid() || !isValidMapTerrainTileAddress(tile)) return std::nullopt;
    const double west=GeoWebMercator::tileXToLon(tile.x,tile.zoom);
    const double east=GeoWebMercator::tileXToLon(double(tile.x)+1,tile.zoom);
    const double north=GeoWebMercator::tileYToLat(tile.y,tile.zoom);
    const double south=GeoWebMercator::tileYToLat(double(tile.y)+1,tile.zoom);
    // Need actual source centres outside each tile edge, not just cell
    // footprints. Only replace tiles fully covered by this one source window.
    if(west<g.longitude(0)||east>g.longitude(g.columns-1)
        ||north>g.latitude(0)||south<g.latitude(g.rows-1)) return std::nullopt;
    const int c0=std::max(0,int(std::floor((west-g.first_longitude_deg)/g.step_lon_deg)));
    const int c1=std::min(g.columns-1,int(std::ceil((east-g.first_longitude_deg)/g.step_lon_deg)));
    const int r0=std::max(0,int(std::floor((g.first_latitude_deg-north)/g.step_lat_deg)));
    const int r1=std::min(g.rows-1,int(std::ceil((g.first_latitude_deg-south)/g.step_lat_deg)));
    // Larger engineering tiles may span more than 65 source samples per
    // axis. Partition the source quads into the same shared-edge patches
    // used by the native mesh builder. Concatenate their indices (never
    // duplicate a quad) and clip once, verifying full tile coverage.
    MapNativeDemMesh source;
    constexpr int stride=MapNativeDemPatch::MaximumSamplesPerAxis-1;
    for(int row=r0;row<r1;row+=stride)
        for(int col=c0;col<c1;col+=stride)
        {
            const std::optional<MapNativeDemMesh> part=buildMapGlobeNativeDemMesh(grid,
                {col,row,std::min(stride+1,c1-col+1),std::min(stride+1,r1-row+1)},
                tile,origin,vertical_exaggeration);
            if(!part||source.vertices.size()+part->vertices.size()>65536) return std::nullopt;
            const std::size_t base=source.vertices.size();
            source.vertices.insert(source.vertices.end(),part->vertices.begin(),part->vertices.end());
            for(std::uint16_t index:part->indices) source.indices.push_back(std::uint16_t(base+index));
        }
    std::optional<MapNativeDemMesh> clipped=mapNativeDemClipToTile(source);
    if(!clipped) return std::nullopt;
    MapGlobeNativeDemTileMesh result;
    result.mesh=std::move(*clipped);
    result.surface_vertex_count=int(result.mesh.vertices.size());
    result.surface_index_count=int(result.mesh.indices.size());
    // Existing crack filler convention: skirt on tile boundaries only.
    // These triangles are excluded from wireframe, picking and collision.
    const double depth=mapGlobeTileSkirtDepthM(tile.zoom,int(tile.y),std::max(1,c1-c0),
                                               vertical_exaggeration,0.0);
    for(int i=0;i<result.surface_index_count;i+=3)
    {
        for(int edge=0;edge<3;++edge)
        {
            const std::uint16_t ia=result.mesh.indices[i+edge],ib=result.mesh.indices[i+(edge+1)%3];
            const MapGlobeSurfaceVertex a=result.mesh.vertices[ia],b=result.mesh.vertices[ib];
            if(!((a.u==b.u&&(a.u==0||a.u==1))||(a.v==b.v&&(a.v==0||a.v==1)))) continue;
            if(a.u==b.u&&a.v==b.v) continue;
            if(result.mesh.vertices.size()+2>65536) return std::nullopt;
            const std::uint16_t sa=std::uint16_t(result.mesh.vertices.size()),sb=std::uint16_t(sa+1);
            result.mesh.vertices.push_back(loweredBy(a,origin,depth));
            result.mesh.vertices.push_back(loweredBy(b,origin,depth));
            result.mesh.indices.insert(result.mesh.indices.end(),{ia,sa,ib,ib,sa,sb});
        }
    }
    return result;
}
