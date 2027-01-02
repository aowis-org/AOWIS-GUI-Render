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

    CHECK(Atlas::chooseCellSize(8192)==1024);
    CHECK(Atlas::chooseCellSize(2048)==512);
    CHECK(Atlas::chooseCellSize(4096,512)==512);
    CHECK(Atlas::chooseCellSize(1024)==256);
    CHECK(Atlas::chooseCellSize(512)==0);
    using Sampling = MapGlobeVehicleShadowSampling;
    Sampling sampling;
    CHECK(!sampling.append({0,0,0},*light,3,7,-24,0));
    CHECK(sampling.append({0,0,0},*light,3,7,-24,512));
    CHECK(near(sampling.casters[3][3],1.0/512));
    CHECK(sampling.append({0,0,0},*light,3,7,-24,1024));
    CHECK(near(sampling.casters[7][3],1.0/1024));
    // The Earth radius never enters the GPU. Origin rebases alter only
    // the local anchor, not the sampled shadow position.
    const Vector earth{6378137.0,1000000.0,1000000.0};
    const Vector caster{earth.x+123.4,earth.y-20.2,earth.z+4.0};
    const Vector localGround{caster.x+ground.x, caster.y+ground.y, caster.z+ground.z};
    const auto subtract = [](Vector a,Vector b) { return Vector{a.x-b.x,a.y-b.y,a.z-b.z}; };
    sampling.setAnchor(subtract(caster,earth));
    CHECK(sampling.append({0,0,0},*light,3,7,-24));
    const auto roofUv = sampling.sampleUv(0,subtract({caster.x,caster.y,caster.z+2.0},earth));
    const auto groundUv = sampling.sampleUv(0,subtract(localGround,earth));
    CHECK(roofUv && groundUv);
    CHECK(std::abs((*roofUv)[0]-(*groundUv)[0])<1e-6);
    CHECK(std::abs((*roofUv)[1]-(*groundUv)[1])<1e-6);
    CHECK(!sampling.sampleUv(0,subtract({caster.x+100,caster.y,caster.z},earth)));
    const Vector closerOrigin{earth.x+120.0,earth.y-21.0,earth.z+2.0};
    sampling.setAnchor(subtract(caster,closerOrigin));
    CHECK(sampling.append({0,0,0},*light,3,7,-24));
    const auto rebasedUv = sampling.sampleUv(0,subtract(localGround,closerOrigin));
    CHECK(rebasedUv && std::abs((*rebasedUv)[0]-(*groundUv)[0])<1e-6
        && std::abs((*rebasedUv)[1]-(*groundUv)[1])<1e-6);
    const Vector above = light->unproject({0,0,8});
    const Vector below = light->unproject({0,0,-25});
    CHECK(!sampling.sampleUv(0,subtract({caster.x+above.x,caster.y+above.y,caster.z+above.z},closerOrigin)));
    CHECK(!sampling.sampleUv(0,subtract({caster.x+below.x,caster.y+below.y,caster.z+below.z},closerOrigin)));
    for (int i=1;i<Atlas::Slots;++i)
        CHECK(sampling.append({double(i)*30.0,0,0},*light,3,7,-24));
    CHECK(!sampling.append({0,0,0},*light,3,7,-24));
    CHECK(sampling.count()==Atlas::Slots);
    CHECK(!sampling.sampleUv(Atlas::Slots,{0,0,0}));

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
    CHECK((order==std::array<std::uint16_t,10>{22,18,19,20,21,24,25,26,17,23}));
    auto sorted = order;
    std::sort(sorted.begin(),sorted.end());
    for (std::size_t i=0;i<sorted.size();++i) CHECK(sorted[i]==17+i);

    // Stress direct terrain sampling, including 50 km sticky render
    // origins. Camera/view matrices are not part of this mapping.
    std::mt19937 rng(12345);
    std::uniform_real_distribution<double> drift(-50000,50000);
    std::uniform_real_distribution<double> nearDrift(-1000,1000);
    std::uniform_real_distribution<double> inside(-2.8,2.8);
    for (int i=0;i<20000;++i) {
        auto &distribution = i < 10000 ? drift : nearDrift;
        const Vector anchor{distribution(rng),distribution(rng),distribution(rng)};
        const Vector p{inside(rng),inside(rng),inside(rng)-5};
        const Vector world = light->unproject(p);
        Sampling instance;
        instance.setAnchor(anchor);
        CHECK(instance.append({0,0,0},*light,3,7,-24));
        // Emulate float terrain vertex input and GPU-side subtraction.
        const Vector position{float(anchor.x+world.x),float(anchor.y+world.y),float(anchor.z+world.z)};
        const auto actual = instance.sampleUv(0,position);
        const auto expected = Atlas::uv(0,p.x,p.y,3);
        CHECK(actual);
        const double errorX = std::abs((*actual)[0]-expected[0])*Atlas::Columns*6.0;
        const double errorY = std::abs((*actual)[1]-expected[1])*Atlas::Rows*6.0;
        // At long sticky-origin distances the float spacing itself can be
        // close to a texel of the new finer atlas. Bound the real metric
        // error independently, and check sub-texel precision near the eye.
        const double limit = i < 10000 ? 0.008 : 0.5*6.0/Atlas::CellSize;
        CHECK(errorX < limit && errorY < limit);
    }
    std::cout << "20,000 local shadow samples; origin rebases, atlas and view order passed\n";
    return EXIT_SUCCESS;
}
