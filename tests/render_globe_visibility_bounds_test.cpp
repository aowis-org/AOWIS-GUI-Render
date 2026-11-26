#include "map/render/map_globe_visibility_bounds.h"
#include <cstdio>
#include <cstdlib>

using namespace MapGlobeVisibility;
namespace {
void check(bool condition, const char *message)
{
    if (!condition) { std::fprintf(stderr, "FAIL: %s\n", message); std::exit(1); }
}
constexpr double a=6378137.0, b=6356752.314245179;
constexpr double pi=3.14159265358979323846;
}
int main()
{
    using Aowis::TerrainWire::TerrainSourceStatistics;
    const TerrainSourceStatistics source{-200.0f,4500.0f,500,0,0};
    const auto coarse = terrainRange(false,1000,1200,source);
    check(coarse.minimum == MinimumLandElevationM && coarse.maximum == MaximumLandElevationM,
          "coarse observations cannot exclude finer terrain");
    const auto partial = terrainRange(false,1000,1200,TerrainSourceStatistics{0,1200,10,2,1});
    check(partial.maximum == MaximumLandElevationM,"partial source cannot narrow bounds");
    const auto native = terrainRange(true,1000,1200,source);
    check(native.minimum == -200 && native.maximum == 4500,"native bounds preserve observed summit and ellipsoid");
    const auto no_source = terrainRange(true,1000,1200,std::nullopt);
    check(no_source.minimum == 0 && no_source.maximum == 1200,"known shared grid bounds contain no-data fallback");
    check(terrainRange(true,300,200,std::nullopt).maximum == MaximumLandElevationM,"invalid grid is unknown");
    check(terrainRange(false,0,1,TerrainSourceStatistics{-20,11000,1,0,0}).maximum == 11000,
          "observations can expand physical fallback");

    const Vec3 eye{a+2000,0,0};
    check(sphereOccluded(eye,{-a,0,0},1000,a,b,1000),"backside culled");
    check(!sphereOccluded(eye,{a,0,0},1000,a,b,1000),"near side retained");
    check(!sphereOccluded({0,0,0},{-a,0,0},1000,a,b,1000),"inside occluder retains nodes");
    // At ~1.9 degrees the sea-level centre is beyond the eye's horizon,
    // but a 4500 m summit remains visible. A sphere containing both survives.
    const double theta=0.033;
    const Vec3 base{a*std::cos(theta),a*std::sin(theta),0};
    const Vec3 summit{(a+4500)*std::cos(theta),(a+4500)*std::sin(theta),0};
    check(sphereOccluded(eye,base,0,a,b,0),"base lies beyond sea horizon");
    check(!sphereOccluded(eye,summit,0,a,b,0),"summit above horizon retained");
    check(!sphereOccluded(eye,{(base.x+summit.x)/2,(base.y+summit.y)/2,0},2250,a,b,0),
          "sphere straddling horizon retained");
    check(!sphereOccluded(eye,base,0,a,b,1000),"negative terrain margin preserves uncertain horizon");
    // A near-limb sphere whose centre is hidden but whose edge can be seen.
    const double sea_horizon=std::acos(a/eye.x);
    const double limb=sea_horizon+0.005;
    const Vec3 hidden{a*std::cos(limb),a*std::sin(limb),0};
    check(sphereOccluded(eye,hidden,0,a,b,0),"hidden limb centre culled");
    check(!sphereOccluded(eye,hidden,4000,a,b,0),"visible sphere edge retained");

    const double flat=farVisibleDistanceM(eye,a,b,0,0);
    const double relief=farVisibleDistanceM(eye,a,b,-1000,10000);
    check(flat>150000 && flat<170000,"sea-level tangent distance");
    check(relief>flat+300000,"far plane includes distant high summits");
    check(farVisibleDistanceM(eye,a,b,-5000,50000)>relief,"exaggeration extends far plane");
    check(farVisibleDistanceM({0,0,0},a,b,-1000,10000)>a,"eye inside uses full envelope");
    // A patch at every Mercator latitude: sample its interior and prove the
    // angular bounding radius never misses any sampled normal direction.
    for (int z=2;z<=15;++z) {
        const double half_lon=pi/std::ldexp(1.0,z);
        for (int y=0;y<64;++y) {
            const double lat0=-1.48+2.96*y/64.0;
            const double lat1=std::min(1.48,lat0+2*half_lon);
            const double mid=(lat0+lat1)/2;
            const double radius=patchAngularRadius(lat0,lat1,half_lon);
            for(int i=0;i<=8;++i) for(int j=0;j<=8;++j) {
                const double lat=lat0+(lat1-lat0)*i/8;
                const double lon=half_lon*(j/4.0-1.0);
                const double h=std::pow(std::sin((lat-mid)/2),2)+std::cos(mid)*std::cos(lat)*std::pow(std::sin(lon/2),2);
                check(2*std::asin(std::sqrt(std::clamp(h,0.0,1.0)))<=radius+1e-12,"patch radius includes interior");
            }
        }
    }
    std::puts("Globe visibility bounds passed");
}
