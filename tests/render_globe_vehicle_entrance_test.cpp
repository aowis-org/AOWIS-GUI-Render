#include "map/render/map_globe_vehicle_entrance.h"

#include <cstdlib>
#include <iostream>
#include <limits>

#define CHECK(condition) do { if (!(condition)) { \
    std::cerr << "SHERP entrance check failed at line " << __LINE__ << ": " << #condition << '\n'; \
    return EXIT_FAILURE; \
} } while (false)

namespace
{
using aowis::physics::Vector;
using Part = MapGlobeEntrancePart;
constexpr std::size_t idx(Part p) { return mapGlobeEntranceIndex(p); }
bool near(double a, double b) { return std::abs(a-b) < 1e-6; }
bool near(Vector a, Vector b) { return near(a.x,b.x) && near(a.y,b.y) && near(a.z,b.z); }
Vector difference(Vector a, Vector b) { return {a.x-b.x,a.y-b.y,a.z-b.z}; }
double length(Vector v) { return std::hypot(v.x,v.y,v.z); }
}

int main()
{
    const auto &times = MapGlobeEntranceTimes;
    CHECK(mapGlobeEntrancePose(-1).closed());
    CHECK(mapGlobeEntrancePose(std::numeric_limits<double>::quiet_NaN()).closed());
    const MapGlobeEntrancePose first = mapGlobeEntrancePose(times[1]);
    CHECK(near(first.upper_deg,-88) && first.lower_deg == 0 && first.ladder_deg == 0 && first.extension_deg == 0);
    const MapGlobeEntrancePose second = mapGlobeEntrancePose(times[2]);
    CHECK(near(second.upper_deg,-88) && near(second.lower_deg,145) && second.ladder_deg == 0);
    const MapGlobeEntrancePose third = mapGlobeEntrancePose(times[3]);
    CHECK(near(third.ladder_deg,215) && third.extension_deg == 0);
    const MapGlobeEntrancePose opened = mapGlobeEntrancePose(times.back());
    CHECK(near(opened.extension_deg,180));
    CHECK(near(mapGlobeEntrancePose((times[2]+times[3])/2).ladder_deg,107.5));
    CHECK(near(mapGlobeEntrancePose(100).extension_deg,180));

    MapGlobeEntranceMotion motion, other;
    motion.setOpen(true,10);
    CHECK(motion.moving() && motion.pose().closed());
    motion.advanceTo(11.7);
    CHECK(motion.pose().ladder_deg > 0 && motion.pose().ladder_deg < 215);
    CHECK(other.pose().closed() && !other.moving());
    const auto before = motion.pose();
    motion.setOpen(false,11.7);
    CHECK(near(motion.pose().ladder_deg,before.ladder_deg));
    motion.advanceTo(12.1);
    CHECK(motion.pose().ladder_deg == 0 && motion.pose().lower_deg < 145);
    const auto reversing = motion.pose();
    motion.advanceTo(11);
    motion.advanceTo(std::numeric_limits<double>::infinity());
    CHECK(near(motion.pose().lower_deg,reversing.lower_deg));
    motion.setOpen(true,12.1);
    CHECK(near(motion.pose().lower_deg,reversing.lower_deg));
    motion.advanceTo(20);
    CHECK(near(motion.pose().extension_deg,180) && !motion.moving());
    motion.setOpen(false,20);
    motion.advanceTo(20.3);
    CHECK(motion.pose().extension_deg > 0 && motion.pose().extension_deg < 180 && near(motion.pose().ladder_deg,215));
    motion.advanceTo(24);
    CHECK(motion.pose().closed() && !motion.moving());
    motion.setOpen(true,25);
    motion.advanceTo(26);
    motion.reset();
    CHECK(motion.pose().closed() && !motion.moving() && !motion.targetOpen());

    // Pivots from the supplied model, converted from glTF X/up/forward
    // to the renderer's X/forward/up before applying the hinge deltas.
    const MapGlobeEntrancePivots pivots{{
        {0,1.33976,2.104}, {0,1.674,1.100}, {.05,1.40045,1.505},
        {.05,1.43536,1.19650}, {-.626,1.42175,1.575}, {-.626,1.34435,1.915},
        {.626,1.42175,1.575}, {.626,1.34435,1.915},
        {0,-1.625,2.273},{0,-1.635,1.300},{0,-1.680,1.815},{0,-1.735,1.355},
        {-.603,-1.52,1.86},{-.603,-1.585,2.11},{.603,-1.52,1.86},{.603,-1.585,2.11},
        {-.565,-1.53,1.805},{-.565,-1.57,1.805},{.565,-1.53,1.805},{.565,-1.57,1.805}
    }};
    const MapGlobeEntranceTransforms rest = mapGlobeEntranceTransforms(pivots,{});
    const Vector probe{.25,1.5,1.3};
    for (const MapGlobeEntranceTransform &m : rest) CHECK(near(m.map(probe),probe));
    // Validate the full opening/closing trajectory: parent-relative hinge
    // centres never drift, the telescoping pieces stay in their sockets,
    // strut length stays within the actual .265 + .305 m assembly, and
    // every delta is a rigid (unit-scale) transform.
    for (int step=0; step<=610; ++step)
    {
        const auto pose = mapGlobeEntrancePose(step*0.005);
        const auto transforms = mapGlobeEntranceTransforms(pivots,pose);
        for (const MapGlobeEntranceTransform &m : transforms)
            CHECK(near(length(difference(m.map({.1,.2,.3}),m.map({.2,.3,.4}))),std::sqrt(.03)));
        for (Part part : {Part::Upper,Part::Lower})
            CHECK(near(transforms[idx(part)].map(pivots[idx(part)]),pivots[idx(part)]));
        CHECK(near(transforms[idx(Part::Ladder)].map(pivots[idx(Part::Ladder)]),
            transforms[idx(Part::Lower)].map(pivots[idx(Part::Ladder)])));
        CHECK(near(transforms[idx(Part::Extension)].map(pivots[idx(Part::Extension)]),
            transforms[idx(Part::Ladder)].map(pivots[idx(Part::Extension)])));
        for (Part body : {Part::LeftBody,Part::RightBody})
        {
            const std::size_t i = idx(body), j = i+1;
            const Vector a = pivots[i], b = pivots[j], end = transforms[idx(Part::Upper)].map(b);
            CHECK(near(transforms[i].map(a),a));
            CHECK(near(transforms[j].map(b),end));
            const Vector d = difference(end,a), old = difference(b,a);
            CHECK(length(d) > .33 && length(d) < .57);
            const Vector aligned = transforms[i].rotate(old);
            CHECK(near(aligned.y*d.z-aligned.z*d.y,0));
            CHECK(aligned.y*d.y+aligned.z*d.z > 0);
        }
    }
    // The classic split rear hatch opens upper glazing, lower loading
    // platform, then each ladder section. Closing reverses that order.
    MapGlobeEntranceMotion rear(MapGlobeEntranceSide::Rear);
    rear.setOpen(true,30);
    rear.advanceTo(30+MapGlobeRearEntranceTimes[1]);
    CHECK(near(rear.pose().rear_upper_deg,88) && near(rear.pose().rear_lower_deg,0));
    rear.advanceTo(30+MapGlobeRearEntranceTimes[2]);
    CHECK(near(rear.pose().rear_lower_deg,-90) && near(rear.pose().rear_ladder_deg,0));
    rear.advanceTo(30+MapGlobeRearEntranceTimes[3]);
    CHECK(near(rear.pose().rear_ladder_deg,100) && near(rear.pose().rear_extension_deg,0));
    rear.advanceTo(33);
    CHECK(near(rear.pose().rear_extension_deg,-180) && !rear.moving());
    const auto rearTransform=mapGlobeEntranceTransforms(pivots,rear.pose());
    const auto gate=rearTransform[idx(Part::RearLower)];
    const auto freeEdge=gate.map({0,-1.574,1.806});
    CHECK(freeEdge.y < -2.13 && freeEdge.z > 1.33 && freeEdge.z < 1.39);
    const auto windowEdge=rearTransform[idx(Part::RearUpper)].map({0,-1.60,1.85});
    CHECK(windowEdge.y < -2.0 && windowEdge.z > 2.20);
    const auto rearMain=rearTransform[idx(Part::RearLadder)].map({0,-1.680,1.414});
    const auto rearBottom=rearTransform[idx(Part::RearExtension)].map({0,-1.735,1.747});
    CHECK(std::abs(rearMain.z-.860)<.002 && std::abs(rearBottom.z-.425)<.002);
    for (double t=0;t<=MapGlobeRearEntranceSeconds;t+=.005)
    {
        const auto transforms=mapGlobeEntranceTransforms(pivots,mapGlobeRearEntrancePose(t));
        for (std::size_t i=0;i<idx(Part::RearUpper);++i)
            CHECK(near(transforms[i].map(probe),probe));
        for (Part part : {Part::RearUpper,Part::RearLower})
            CHECK(near(transforms[idx(part)].map(pivots[idx(part)]),pivots[idx(part)]));
        CHECK(near(transforms[idx(Part::RearLadder)].map(pivots[idx(Part::RearLadder)]),
            transforms[idx(Part::RearLower)].map(pivots[idx(Part::RearLadder)])));
        CHECK(near(transforms[idx(Part::RearExtension)].map(pivots[idx(Part::RearExtension)]),
            transforms[idx(Part::RearLadder)].map(pivots[idx(Part::RearExtension)])));
        for (Part body : {Part::RearLeftBody,Part::RearRightBody})
        {
            const std::size_t i=idx(body),j=i+1;
            const Vector a=pivots[i],b=pivots[j],end=transforms[idx(Part::RearUpper)].map(b);
            CHECK(near(transforms[i].map(a),a) && near(transforms[j].map(b),end));
            CHECK(length(difference(end,a)) > .2 && length(difference(end,a)) < .48);
        }
        for (Part cable : {Part::RearLeftCableFixed,Part::RearRightCableFixed})
        {
            const std::size_t i=idx(cable),j=i+1;
            const Vector a=pivots[i],b=pivots[j],end=transforms[idx(Part::RearLower)].map(b);
            const double total=length(difference(gate.map(b),a))+.004;
            const auto restMid=mapGlobeRearCableMidpoint(a,b,total);
            const auto mid=transforms[i].map(restMid);
            CHECK(near(transforms[i].map(a),a) && near(transforms[j].map(b),end));
            CHECK(near(mid,transforms[j].map(restMid)));
            CHECK(near(length(difference(mid,a)),total*.5));
            CHECK(near(length(difference(mid,end)),total*.5));
        }
    }
    rear.setOpen(false,33,2.0);
    rear.advanceTo(34.5);
    CHECK(!rear.moving() && rear.pose().closed());
    const auto deployed = mapGlobeEntranceTransforms(pivots,opened);
    const Vector windowBottom = deployed[idx(Part::Upper)].map({0,1.5084,1.56});
    CHECK(windowBottom.y > 1.8 && windowBottom.z > 2.0);
    const Vector hatchTop = deployed[idx(Part::Lower)].map({.05,1.50,1.55});
    CHECK(hatchTop.y > 1.85 && hatchTop.z < 1.10);
    // Compare the deployed rung heights to the generator's open-pose
    // checks using the model's rest ladder direction and rung offsets.
    const double n = std::hypot(.31,1.0);
    const auto &ladder = pivots[idx(Part::Ladder)];
    const auto &extension = pivots[idx(Part::Extension)];
    const Vector upperStep = deployed[idx(Part::Ladder)].map({ladder.x,ladder.y+.262*.31/n,ladder.z-.262/n});
    const Vector lowerStep = deployed[idx(Part::Extension)].map({extension.x,extension.y-.252*.31/n,extension.z+.252/n});
    CHECK(std::abs(upperStep.z-.675)<.002 && std::abs(lowerStep.z-.376)<.002);
    std::cout << "Entrance timeline, signed hinge sweep, nested pivots, strut extension and rung positions passed\n";
    return EXIT_SUCCESS;
}
