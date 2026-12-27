#include "map/render/map_globe_vehicle_access.h"

#include <array>
#include <cstdlib>
#include <iostream>

#define CHECK(condition) do { if (!(condition)) { \
    std::cerr << "Chase stress failed at line " << __LINE__ << ": " << #condition << '\n'; \
    return EXIT_FAILURE; \
} } while (false)

namespace
{
using Vector = aowis::physics::Vector;
using aowis::physics::BodyState;
using Result = MapGlobeChaseTransitionResult;

double distance(Vector a, Vector b)
{
    return std::hypot(a.x-b.x,a.y-b.y,a.z-b.z);
}

Vector sample(Vector a, Vector b, double t)
{
    return {std::lerp(a.x,b.x,t),std::lerp(a.y,b.y,t),std::lerp(a.z,b.z,t)};
}

// Independent, deterministic height fields: steep bank, abrupt ridge and
// incomplete streaming coverage. Not substitutes for a real Jolt mesh.
std::optional<double> heightAt(Vector p, int scenario)
{
    if (scenario == 0)
        return 0.75*p.x - 0.4*p.z;
    if (scenario == 1)
        return p.z > 2.0 && p.z < 5.0 ? 6.5 : 0.0;
    if (p.x > 0.5 && p.x < 4.0)
        return std::nullopt;
    return 0.0;
}

bool pathClear(Vector a, Vector b, int scenario, bool unknown_blocks)
{
    const double length = distance(a,b);
    const auto clearance = [&](double t) -> std::optional<double> {
        const Vector p = sample(a,b,t);
        const auto h = heightAt(p,scenario);
        if (!h)
            return unknown_blocks ? std::optional<double>{0.0} : std::nullopt;
        return p.y-*h;
    };
    if (length <= 1e-6)
        return clearance(0.0).value_or(1.0) >= 0.3;
    return mapGlobeChaseTerrainDistance(length,0.3,clearance) >= length;
}

bool finite(Vector p)
{
    return std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z);
}
}

int main()
{
    const Vector extent{0.8,1.2,2.0};
    const double minimum = mapGlobeChaseMinimumDistance(extent,0.3);
    std::array<BodyState,4> bodies{};
    for (BodyState &body : bodies)
        body.center = {0,4,0};
    // Upright, on its side, upside down and nose vertical. Valid
    // orthonormal chassis axes; the chase orbit retains a level horizon.
    bodies[1].axisX = {0,1,0};
    bodies[1].axisY = {-1,0,0};
    bodies[2].axisX = {-1,0,0};
    bodies[2].axisY = {0,-1,0};
    bodies[3].axisY = {0,0,-1};
    bodies[3].axisZ = {0,1,0};

    unsigned attempts = 0, animated = 0, cuts = 0, unknown_sweeps = 0;
    for (const BodyState &body : bodies)
        for (int scenario = 0; scenario < 3; ++scenario)
            for (double yaw = -180; yaw < 180; yaw += 30)
                for (double pitch : {-75.0,-25.0,0.0,30.0,75.0})
                    for (double zoom : {0.65,1.0,4.0})
                    {
                        const auto previous = mapGlobeVehicleChaseCamera(body,extent,yaw,pitch,zoom);
                        const auto target = mapGlobeVehicleChaseCamera(body,extent,yaw+90,-35,zoom);
                        CHECK(finite(previous.eye) && finite(target.eye));
                        CHECK(std::isfinite(previous.heading_deg) && std::isfinite(target.elevation_deg));
                        const auto visible = [&](Vector p) { return pathClear(body.center,p,scenario,false); };
                        // The caller only attempts transitions toward accepted targets.
                        if (!visible(target.eye) || distance(body.center,target.eye) < minimum)
                            continue;
                        for (double dt : {0.0,1.0/144.0,1.0/30.0,0.25})
                        {
                            ++attempts;
                            Result outcome = Result::None;
                            const auto sweep = [&](Vector a, Vector b) {
                                const bool clear = pathClear(a,b,scenario,true);
                                if (!clear && scenario == 2 && pathClear(a,b,scenario,false))
                                    ++unknown_sweeps;
                                return clear;
                            };
                            const auto next = mapGlobeChaseTransition(body.center,previous.eye,target,minimum,
                                dt,visible,sweep,&outcome);
                            if (next)
                            {
                                ++animated;
                                CHECK(outcome == Result::Animated);
                                CHECK(finite(next->eye));
                                CHECK(distance(body.center,next->eye) >= minimum-1e-6);
                                CHECK(mapGlobeChaseSegmentOutside(body.center,previous.eye,next->eye,minimum));
                                CHECK(visible(previous.eye) && visible(next->eye));
                                CHECK(pathClear(previous.eye,next->eye,scenario,true));
                            }
                            else
                            {
                                CHECK(mapGlobeChaseTransitionWasCut(outcome) || outcome == Result::Arrived);
                                if (mapGlobeChaseTransitionWasCut(outcome))
                                    ++cuts;
                            }
                        }
                    }
    CHECK(attempts > 1000 && animated > 100 && cuts > 100 && unknown_sweeps > 0);

    // Check classification without terrain ambiguity.
    const Vector center{0,0,0}, previous{0,0,6};
    const MapGlobeVehicleChase target{{6,0,0},-90,0};
    const auto clear = [](Vector) { return true; };
    const auto clearSweep = [](Vector,Vector) { return true; };
    Result result = Result::None;
    CHECK(mapGlobeChaseTransition(center,previous,target,3,0.016,clear,clearSweep,&result));
    CHECK(result == Result::Animated);
    CHECK(!mapGlobeChaseTransition(center,center,target,3,0.016,clear,clearSweep,&result));
    CHECK(result == Result::InvalidExterior);
    CHECK(!mapGlobeChaseTransition(center,target.eye,target,3,0.016,clear,clearSweep,&result));
    CHECK(result == Result::Arrived && !mapGlobeChaseTransitionWasCut(result));
    CHECK(!mapGlobeChaseTransition(center,{0,0,3},{{3,0,0},-90,0},3,0.016,clear,clearSweep,&result));
    CHECK(result == Result::VehicleClearance);
    CHECK(!mapGlobeChaseTransition(center,previous,target,3,0.016,
        [&](Vector p) { return distance(p,previous)>1e-7; },clearSweep,&result));
    CHECK(result == Result::PreviousOccluded);
    CHECK(!mapGlobeChaseTransition(center,previous,target,3,0.016,
        [&](Vector p) { return distance(p,previous)<1e-7; },clearSweep,&result));
    CHECK(result == Result::IntermediateOccluded);
    CHECK(!mapGlobeChaseTransition(center,previous,target,3,0.016,clear,
        [](Vector,Vector) { return false; },&result));
    CHECK(result == Result::SweepBlocked);
    std::cout << attempts << " transition attempts; " << animated << " animated, "
              << cuts << " rejected; " << unknown_sweeps << " unknown-terrain sweep rejections\n";
    return EXIT_SUCCESS;
}
