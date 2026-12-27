#include "map/render/map_globe_vehicle_shadow.h"

#include <cstdlib>
#include <iostream>
#include <random>

#define CHECK(condition) do { if (!(condition)) { \
    std::cerr << "Vehicle shadow geometry failed at line " << __LINE__ << ": " << #condition << '\n'; \
    return EXIT_FAILURE; \
} } while (false)

namespace
{
using Vector = aowis::physics::Vector;
using Frame = MapGlobeVehicleShadowFrame;
using Atlas = MapGlobeVehicleShadowAtlas;
bool near(double a,double b) { return std::abs(a-b)<1e-8; }
bool near(Vector a,Vector b) { return near(a.x,b.x)&&near(a.y,b.y)&&near(a.z,b.z); }
}

int main()
{
    // Same cartographic northwest sun at 45 degrees: the ground shadow
    // must extend southeast, not follow camera or chassis heading.
    const auto light = Frame::make({-0.5,0.5,std::sqrt(0.5)},{0,0,1});
    CHECK(light);
    const Vector roof{0,0,2};
    const Vector ground{std::sqrt(2.0),-std::sqrt(2.0),0};
    const Vector a = light->project(roof), b = light->project(ground);
    CHECK(near(a.x,b.x) && near(a.y,b.y) && a.z>b.z);
    CHECK(near(light->unproject(a),roof) && near(light->unproject(b),ground));
    CHECK(near(Frame::dot(light->right,light->up),0) && near(Frame::dot(light->right,light->sun),0));
    CHECK(Frame::make({0,0,1},{0,0,1})); // Sun directly overhead.
    CHECK(!Frame::make({0,0,-1},{0,0,1}));
    CHECK(!Frame::make({1,0,0},{0,0,1}));

    // A very large DEM triangle over a steep slope still receives a
    // small, correctly clipped shadow; all clipped vertices stay on it.
    const std::array<Vector,3> slope{{{-40,-30,-24},{40,-30,16},{0,50,12}}};
    const auto normal = Frame::cross({80,0,40},{40,80,36});
    const auto clipped = mapGlobeVehicleShadowClip(slope,3,7,-24);
    CHECK(clipped.count>=3 && clipped.count<=9);
    for (std::size_t i=0;i<clipped.count;++i)
    {
        const Vector p=clipped.points[i];
        CHECK(std::abs(p.x)<=3+1e-8 && std::abs(p.y)<=3+1e-8 && p.z>=-24-1e-8 && p.z<=7+1e-8);
        CHECK(std::abs(Frame::dot(normal,{p.x-slope[0].x,p.y-slope[0].y,p.z-slope[0].z}))<1e-6);
    }
    CHECK(mapGlobeVehicleShadowClip({{{4,-1,0},{5,1,0},{6,0,0}}},3,7,-24).count==0);
    CHECK(mapGlobeVehicleShadowClip({{{0,0,9},{1,0,9},{0,1,10}}},3,7,-24).count==0);
    CHECK(mapGlobeVehicleShadowClip({{{0,0,-25},{1,0,-25},{0,1,-26}}},3,7,-24).count==0);
    CHECK(mapGlobeVehicleShadowClip({{{0,0,0},{1,0,0},{0,1,0}}},3,7,-24).count==3);
    CHECK(mapGlobeVehicleShadowClip(slope,0,7,-24).count==0);
    CHECK(mapGlobeVehicleShadowClip({{{-3,-3,-24},{3,-3,-24},{3,3,7}}},3,7,-24).count==3);

    // Every atlas cell maps identically between the render-target caster
    // and the terrain texture sampler on either framebuffer origin.
    for (int slot=0;slot<Atlas::Slots;++slot)
        for (double x : {-2.5,0.0,2.5})
            for (double y : {-2.5,0.0,2.5})
            {
                const auto uv = Atlas::uv(slot,x,y,3);
                CHECK(uv[0]>double(slot%Atlas::Columns)/Atlas::Columns);
                CHECK(uv[0]<double(slot%Atlas::Columns+1)/Atlas::Columns);
                CHECK(uv[1]>double(slot/Atlas::Columns)/Atlas::Rows);
                CHECK(uv[1]<double(slot/Atlas::Columns+1)/Atlas::Rows);
                const auto gl = Atlas::clip(slot,x,y,3,true);
                const auto vk = Atlas::clip(slot,x,y,3,false);
                CHECK(near((gl[0]+1)/2,uv[0]) && near((gl[1]+1)/2,uv[1]));
                CHECK(near((vk[0]+1)/2,uv[0]) && near((1-vk[1])/2,uv[1]));
            }
    const auto order = mapGlobeVehicleShadowViewOrder<4>(17);
    CHECK((order==std::array<std::uint16_t,7>{22,18,19,20,21,17,23}));
    auto sorted = order;
    std::sort(sorted.begin(),sorted.end());
    for (std::size_t i=0;i<sorted.size();++i) CHECK(sorted[i]==17+i);

    // Fuzz clipping over large terrain triangles including the prism's
    // boundaries. Check the bound and original plane under UBSan.
    std::mt19937 rng(12345);
    std::uniform_real_distribution<double> coordinate(-80,80);
    for (int i=0;i<20000;++i) {
        std::array<Vector,3> triangle;
        for (Vector &v : triangle) v={coordinate(rng),coordinate(rng),coordinate(rng)};
        const auto poly=mapGlobeVehicleShadowClip(triangle,3,7,-24);
        CHECK(poly.count<=9);
        const Vector v0=triangle[0],v1=triangle[1],v2=triangle[2];
        const Vector n=Frame::cross({v1.x-v0.x,v1.y-v0.y,v1.z-v0.z},
                                    {v2.x-v0.x,v2.y-v0.y,v2.z-v0.z});
        for (std::size_t j=0;j<poly.count;++j) {
            const Vector p=poly.points[j];
            CHECK(std::abs(p.x)<=3+1e-8 && std::abs(p.y)<=3+1e-8 &&
                p.z>=-24-1e-8 && p.z<=7+1e-8);
            CHECK(std::abs(Frame::dot(n,{p.x-v0.x,p.y-v0.y,p.z-v0.z}))<1e-6);
        }
    }
    std::cout << "20,000 clipped terrain triangles; light frame, atlas and view order passed\n";
    return EXIT_SUCCESS;
}
