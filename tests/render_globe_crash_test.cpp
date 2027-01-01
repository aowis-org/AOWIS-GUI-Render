#include "map/render/map_globe_character.h"
#include "map/render/map_globe_character_ragdoll.h"
#include "map/render/map_globe_character_seat.h"
#include "physics/physics_world.h"

#include <QFile>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <functional>

using namespace aowis::physics;

namespace
{
int failures = 0;
void check(bool ok, const char *what)
{
    if (ok)
        return;
    std::fprintf(stderr, "FAIL: %s\n", what);
    ++failures;
}

constexpr double Step = 1.0 / 60.0;

VehicleCollisionShape bikeShape()
{
    VehicleCollisionShape bike;
    bike.motorcycle = true;
    bike.chassisCenter = {0, .025, .053};
    bike.chassisHalfExtent = {.30, .37, .62};
    bike.wheels[0] = {{0, -.391, -.792}, .363, .09};
    bike.wheels[1] = {{0, -.407, .808}, .347, .125};
    bike.characterBoxes = {{{0, .465, -.35}, {.45, .09, .13}, 0}, {{0, .325, .76}, {.19, .12, .27}, 0}, {{0, .605, -.53}, {.20, .15, .09}, 0},
        {{-.37, -.075, .73}, {.11, .18, .22}, 0}, {{.37, -.075, .73}, {.11, .18, .22}, 0}};
    return bike;
}

struct Scene
{
    World world;
    World::Body bike = 0;
    explicit Scene(double slope = 0.0)
    {
        constexpr double Size = 400;
        const double rise = Size * std::tan(slope);
        this->world.addTerrainMesh({}, {{-Size, rise, -Size}, {-Size, -rise, Size}, {Size, -rise, Size}, {Size, rise, -Size}}, {0, 1, 2, 0, 2, 3});
        BodyState initial;
        initial.center = {0, 1, 0};
        this->bike = this->world.addDynamicVehicleBody(bikeShape(), initial, 320);
        this->world.parkVehicle(this->bike);
        run(2.0);
    }
    void run(double seconds, const std::function<void()> &each = {})
    {
        for (int i = 0; i < int(std::lround(seconds / Step)); ++i)
        {
            this->world.advance(Step);
            if (each)
                each();
        }
    }
    bool crashed() const
    {
        VehicleCrash crash;
        return this->world.vehicleCrash(this->bike, crash);
    }
    BodyState state() const
    {
        BodyState result;
        this->world.bodyState(this->bike, result);
        return result;
    }
    // A heavy box that slides into the bike's side.
    void hit(double speed)
    {
        const BodyState bike_now = state();
        BodyState car;
        car.center = {bike_now.center.x - 3.0, bike_now.center.y + 0.1, bike_now.center.z};
        car.linearVelocity = {speed, 0, 0};
        this->world.addDynamicBox({.9, .5, 1.8}, car, 1200);
    }
};

void bikeTests()
{
    {
        Scene scene;
        scene.hit(2.0);
        scene.run(3.0);
        check(!scene.crashed() && scene.state().axisY.y > 0.95, "a nudge only rocks the parked bike");
    }
    Scene scene;
    scene.hit(12.0);
    scene.run(6.0);
    check(scene.crashed(), "a hard hit knocks it over");
    BodyState lying = scene.state();
    check(std::abs(lying.axisY.y) < 0.6, "it lies on its side");
    check(std::hypot(lying.linearVelocity.x, lying.linearVelocity.y, lying.linearVelocity.z) < 0.1, "and comes to rest");
    check(lying.center.y > 0.15 && lying.center.y < 0.8, "on the ground");
    // Back on its wheels.
    BodyState upright;
    upright.center = {lying.center.x, 0.80, lying.center.z};
    check(scene.world.raiseVehicle(scene.bike, upright, 0.9), "can be picked up");
    scene.run(0.5);
    VehicleCrash crash;
    check(scene.world.vehicleCrash(scene.bike, crash) && crash.raising, "on the way up");
    scene.run(3.0);
    check(!scene.crashed() && scene.state().axisY.y > 0.97, "stands again");
    VehicleWheelStates wheels;
    check(scene.world.vehicleWheelStates(scene.bike, wheels) && wheels[0].grounded && wheels[1].grounded, "on both wheels");
    for (int i = 0; i < 180; ++i)
    {
        scene.world.setVehicleDriveInput(scene.bike, {1, 0, false});
        scene.world.advance(Step);
    }
    check(!scene.crashed() && std::abs(scene.state().linearVelocity.z) > 5.0, "and can be ridden");

    // Into a wall, at speed.
    Scene wall;
    wall.world.addBox({0, 1, -45}, {6, 3, .5}, false);
    double fastest = 0;
    for (int i = 0; i < 600 && !wall.crashed(); ++i)
    {
        wall.world.setVehicleDriveInput(wall.bike, {1, 0, false});
        wall.world.advance(Step);
        fastest = std::max(fastest, -wall.state().linearVelocity.z);
    }
    check(wall.world.vehicleCrash(wall.bike, crash), "a wall is a crash");
    check(fastest > 8.0 && -crash.velocityBefore.z > 0.8 * fastest, "the speed before it is known");

    // On a slope, across and along, it stands.
    Scene hill(0.6);
    hill.run(4.0);
    check(!hill.crashed(), "stands on a slope");
}

// Falls from a height with some speed; what it looks like meanwhile.
void dollTest(const char *name, std::vector<RagdollPart> parts, const Vector &speed, double lift)
{
    World world;
    world.addBox({0, -1, 0}, {200, 1, 200}, false);
    for (RagdollPart &part : parts)
    {
        part.pose.center.y += lift;
        part.pose.linearVelocity = speed;
    }
    const World::Ragdoll doll = world.addRagdoll(parts);
    check(doll != 0, name);
    std::vector<BodyState> now, before;
    double lowest = 9, apart = 0, fastest = 0;
    world.ragdollState(doll, before);
    const std::vector<BodyState> first = before;
    for (int i = 0; i < 480; ++i)
    {
        world.advance(Step);
        check(world.ragdollState(doll, now), "state of a doll");
        for (std::size_t k = 0; k < now.size(); ++k)
        {
            lowest = std::min(lowest, now[k].center.y);
            fastest = std::max(fastest, std::hypot(now[k].linearVelocity.x, now[k].linearVelocity.y, now[k].linearVelocity.z));
            if (parts[k].parent < 0)
                continue;
            // The joint seen from the parent does not move.
            const std::size_t p = std::size_t(parts[k].parent);
            const std::function<Vector(const std::vector<BodyState> &)> local = [&](const std::vector<BodyState> &s)
            {
                const Vector d{s[k].center.x - s[p].center.x, s[k].center.y - s[p].center.y, s[k].center.z - s[p].center.z};
                return Vector{d.x * s[p].axisX.x + d.y * s[p].axisX.y + d.z * s[p].axisX.z, d.x * s[p].axisY.x + d.y * s[p].axisY.y + d.z * s[p].axisY.z,
                              d.x * s[p].axisZ.x + d.y * s[p].axisZ.y + d.z * s[p].axisZ.z};
            };
            const Vector a = local(first), b = local(now);
            apart = std::max(apart, std::hypot(a.x - b.x, a.y - b.y, a.z - b.z));
        }
    }
    double left = 0;
    for (const BodyState &part : now)
        left = std::max(left, std::hypot(part.linearVelocity.x, part.linearVelocity.y, part.linearVelocity.z));
    std::printf("%s: lowest %.2f, joints apart %.3f, fastest %.1f, at the end %.3f, pelvis %.2f, head %.2f\n", name, lowest, apart, fastest, left,
                now[0].center.y, now[3].center.y);
    check(lowest > -0.05, "stays on the ground");
    check(apart < 0.09, "stays in one piece");
    check(fastest < 1.4 * std::hypot(speed.x, speed.y, speed.z) + 9.0, "no burst of speed");
    check(left < 0.15, "comes to rest");
    check(now[0].center.y < 0.35 && now[3].center.y < 0.6, "lies down");
}
}

int main(int argc, char **argv)
{
    bikeTests();
    dollTest("drop", MapGlobeCharacterRagdoll::standing(), {1, 0, 0}, 0.1);
    dollTest("throw", MapGlobeCharacterRagdoll::standing(), {3, 4, -14}, 0.5);
    for (int i = 1; i < argc; ++i)
    {
        QFile file(QString::fromLocal8Bit(argv[i]));
        MapGlobeVehicleAsset asset;
        QString error;
        if (!file.open(QIODevice::ReadOnly) || !mapGlobeLoadVehicleAsset(file.readAll(), asset, error, {}))
            continue;
        MapGlobeCharacterRagdoll figure;
        figure.bind(asset);
        check(figure.ready(), "a figure can fall");
        MapGlobeCharacterAnimator animator;
        animator.useStridesOf(asset);
        const std::vector<std::vector<QMatrix4x4>> poses{animator.skinMatrices(asset),
            mapGlobeSeatedPose(asset, mapGlobeSeat(MapGlobeVehicleKind::Motorbike), 1.8f)};
        for (const std::vector<QMatrix4x4> &pose : poses)
        {
            const std::vector<RagdollPart> parts = figure.parts(pose);
            std::vector<BodyState> states;
            for (const RagdollPart &part : parts)
                states.push_back(part.pose);
            const std::vector<QMatrix4x4> back = figure.skin(states, pose);
            float worst = 0;
            for (std::size_t k = 0; k < pose.size(); ++k)
                worst = std::max(worst, (back[k].map(QVector3D(0, 1, 0)) - pose[k].map(QVector3D(0, 1, 0))).length());
            std::printf("there and back: %.3f m\n", double(worst));
            check(worst < 0.12f, "the fall begins in the pose before it");
            dollTest("figure", parts, {0, 1, -10}, 0.05);
        }
    }
    if (failures == 0)
        std::puts("crashes: ok");
    return failures == 0 ? 0 : 1;
}
