#include "physics/physics_world.h"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <iostream>
#include <random>
#include <vector>

using namespace aowis::physics;
#define CHECK(condition) do { if (!(condition)) { \
    std::cerr << "Motorcycle physics failed at line " << __LINE__ << ": " << #condition << '\n'; \
    return EXIT_FAILURE; } } while (false)

namespace {
constexpr double dt = 1.0/60.0;
constexpr double degrees = 57.29577951308232;
double dot(const Vector &a, const Vector &b) { return a.x*b.x + a.y*b.y + a.z*b.z; }

VehicleCollisionShape bikeShape()
{
    VehicleCollisionShape bike;
    bike.motorcycle = true;
    bike.chassisCenter = {0,.025,.053};
    bike.chassisHalfExtent = {.30,.37,.62};
    bike.wheels[0] = {{0,-.391,-.792},.363,.09};
    bike.wheels[1] = {{0,-.407,.808},.347,.125};
    return bike;
}

// Speed, lean (against true vertical) and yaw rate; right is positive.
struct Ride {
    double speed = 0, side = 0, lean = 0, yaw = 0;
    VehicleWheelStates wheels;
    BodyState body;
};

struct Track {
    World world;
    World::Body bike = 0;
    bool ok = true;

    // Ahead (-Z) is uphill by slope, the right-hand side by sideSlope.
    explicit Track(double slope = 0, double sideSlope = 0)
    {
        constexpr double size = 1000;
        const double z = size*std::tan(slope/degrees), x = size*std::tan(sideSlope/degrees);
        this->ok = this->world.addTerrainMesh({},
            {{-size,z-x,-size},{-size,-z-x,size},{size,-z+x,size},{size,z+x,-size}},{0,1,2,0,2,3}) != 0;
        BodyState initial;
        initial.center = {0,1,0};
        this->bike = this->world.addDynamicVehicleBody(bikeShape(),initial,320);
        this->ok = this->ok && this->bike != 0;
        for (int i=0;i<240;++i) this->ok = this->world.advance(dt) && this->ok;
    }
    Ride step(const VehicleDriverInput &input)
    {
        Ride ride;
        this->ok = this->world.setVehicleDriveInput(this->bike,input) && this->world.advance(dt)
            && this->world.bodyState(this->bike,ride.body)
            && this->world.vehicleWheelStates(this->bike,ride.wheels) && this->ok;
        ride.speed = -dot(ride.body.linearVelocity,ride.body.axisZ);
        ride.side = dot(ride.body.linearVelocity,ride.body.axisX);
        ride.lean = std::atan2(-ride.body.axisX.y,ride.body.axisY.y);
        ride.yaw = -ride.body.angularVelocity.y;
        return ride;
    }
    Ride ride(const VehicleDriverInput &input, double seconds)
    {
        Ride result;
        for (int i=0;i<int(std::lround(seconds/dt));++i) result = step(input);
        return result;
    }
};

int ridingTests()
{
    // Straight ahead: no weaving, reaches its governed speed.
    {
        Track track;
        CHECK(track.ok);
        double peakLean = 0, leftmost = 1, rightmost = -1;
        Ride now;
        for (int i=0;i<600;++i) {
            now = track.step({1,0});
            peakLean = std::max(peakLean,std::abs(now.lean));
            if (i < 420) continue;
            leftmost = std::min(leftmost,now.lean);
            rightmost = std::max(rightmost,now.lean);
        }
        std::cerr << "Straight: lean varies by " << (rightmost-leftmost)*degrees << " deg\n";
        CHECK(now.speed > 21 && now.speed < 24);
        CHECK(peakLean*degrees < 1.5 && (rightmost-leftmost)*degrees < 0.8 && std::abs(now.body.center.x) < 6);
        now = track.ride({1,0,true},9);
        CHECK(now.speed*3.6 > 150 && now.speed*3.6 < 166);
        // Releasing everything slows down and holds.
        now = track.ride({},1);
        CHECK(now.speed > 35);
        now = track.ride({},26);
        CHECK(std::abs(now.speed) < .05 && track.ok);
    }
    // Leans into a turn, by as much as the turn needs. It used to stay
    // upright (1 to 2 degrees) while cornering at 1 g.
    for (const double turn : {1.0,-1.0})
        for (const bool boost : {false,true}) {
            Track track;
            Ride now = track.ride({1,0,boost},10);
            now = track.ride({1,turn,boost},1.0/6);
            CHECK(now.lean*turn*degrees < 10); // builds up, does not snap
            now = track.ride({1,turn,boost},1.0);
            CHECK(now.lean*turn*degrees > 25);
            now = track.ride({1,turn,boost},2);
            const double needed = std::atan(now.speed*now.yaw/9.81);
            std::cerr << (boost ? "Boosted" : "Normal") << " turn: " << now.speed*3.6 << " km/h, leans "
                      << now.lean*degrees << " deg, needs " << needed*degrees << " deg\n";
            CHECK(now.lean*turn*degrees > 28 && now.lean*turn*degrees < 38);
            CHECK(std::abs(now.lean-needed)*degrees < 4 && std::abs(now.side) < std::max(.5,.02*now.speed));
            now = track.ride({1,0,boost},1.2);
            std::cerr << "Released after 1.2 s: leans " << now.lean*degrees << " deg, turns "
                      << now.yaw*degrees << " deg/s\n";
            // The heading twitches a little with every pulse of the engine.
            CHECK(std::abs(now.lean)*degrees < 3 && std::abs(now.yaw)*degrees < 5);
            // Quick changes of direction do not topple or spin it.
            for (int i=0;i<240;++i) {
                now = track.step({1,(i/45)%2 == 0 ? turn : -turn,boost});
                CHECK(std::abs(now.lean)*degrees < 42 && std::abs(now.yaw) < .8 && std::abs(now.side) < 1.5);
            }
            CHECK(track.ok);
        }
    // Braking, straight and in a turn: stops soon, never swaps sides.
    for (const double turn : {0.0,1.0,-1.0}) {
        Track track;
        track.ride({1,0},10);
        Ride now;
        int steps = 0;
        double lowest = 0;
        do {
            now = track.step({-1,turn});
            if (now.speed > 1.5) lowest = std::min(lowest,now.yaw*turn);
            CHECK(std::abs(now.lean)*degrees < 30 && std::abs(now.side) < 1.5);
        } while (now.speed > .3 && ++steps < 300);
        std::cerr << "Stops in " << steps*dt << " s\n";
        CHECK(steps < 200 && lowest > -.05);
        // Held on, the rider walks the bike backwards; W rides off again.
        now = track.ride({-1,0},2.5);
        CHECK(now.speed < -.7 && now.speed > -1.3 && std::abs(now.lean)*degrees < 2);
        now = track.ride({1,0},2);
        CHECK(now.speed > 3 && track.ok);
    }
    // Slopes: climbs, holds, and stands vertically across a hill.
    {
        Track climb(25);
        Ride now = climb.ride({1,0},7);
        CHECK(now.speed > 4 && std::abs(now.body.axisZ.x) < .08);
        now = climb.ride({},8);
        const BodyState held = now.body;
        now = climb.ride({},4);
        CHECK(std::hypot(now.body.center.x-held.center.x,now.body.center.z-held.center.z) < .2 && climb.ok);
        Track descent(-15);
        descent.ride({1,0},1);
        now = descent.ride({},12);
        CHECK(std::abs(now.speed) < .05 && descent.ok);
        Track across(0,15);
        now = across.ride({1,0},6);
        CHECK(std::abs(now.lean)*degrees < 3 && std::abs(now.body.axisZ.x) < .1 && across.ok);
    }
    return EXIT_SUCCESS;
}

// Hilly ground of 30 m cells, like a DEM: `rough` is the spread of the heights [m].
// 4 km at full speed without falling.
int roughGround(double rough, bool boost)
{
    constexpr double Cell = 30;
    constexpr int Across = 14, Along = 140;
    for (unsigned seed = 0; seed < 4; ++seed) {
        std::mt19937 random(seed);
        std::vector<Vector> vertices;
        std::vector<std::uint32_t> indices;
        for (int k = 0; k <= Along; ++k)
            for (int i = 0; i <= Across; ++i) {
                // Not std::normal_distribution: it differs between compilers.
                double height = -6.0;
                for (int n = 0; n < 12; ++n) height += random() / 4294967296.0;
                height = k < 3 ? 0.0 : rough * (height + 6.0 * std::sin(k * .21 + seed));
                vertices.push_back({(i - Across / 2.0) * Cell, height, 60 - k * Cell});
            }
        for (int k = 0; k < Along; ++k)
            for (int i = 0; i < Across; ++i) {
                const std::uint32_t a = std::uint32_t(k * (Across + 1) + i), b = a + 1, c = a + Across + 1, d = c + 1;
                for (const std::uint32_t corner : {a, b, c, b, d, c}) indices.push_back(corner);
            }
        World world;
        BodyState body;
        body.center = {0,1,0};
        CHECK(world.addTerrainMesh({}, vertices, indices) != 0);
        const World::Body bike = world.addDynamicVehicleBody(bikeShape(), body, 320);
        CHECK(bike != 0);
        for (int i = 0; i < 200; ++i) CHECK(world.advance(dt));
        double fastest = 0;
        for (int i = 0; i < 60 * 240 && body.center.z > 60 - Along * Cell + 200 && std::abs(body.center.x) < 190; ++i) {
            CHECK(world.setVehicleDriveInput(bike, {1,0,boost}) && world.advance(dt) && world.bodyState(bike, body));
            VehicleCrash crash;
            if (world.vehicleCrash(bike, crash)) {
                std::cerr << "Fell at " << body.center.z << " m, seed " << seed << '\n';
                return EXIT_FAILURE;
            }
            fastest = std::max(fastest, std::hypot(body.linearVelocity.x, body.linearVelocity.z));
        }
        CHECK(fastest * 3.6 > (boost ? 150 : 75) && body.center.z < -1500);
    }
    return EXIT_SUCCESS;
}

// Seconds from standing to this speed up a slope, at most 60.
double secondsTo(double kmh, double slope, bool boost)
{
    Track track(slope);
    for (int i = 0; i < 3600; ++i)
        if (track.step({1,0,boost}).speed * 3.6 > kmh) return i * dt;
    return 60;
}

int powerTests()
{
    const double usual = secondsTo(50, 0, false), hundred = secondsTo(100, 0, true), steep = secondsTo(50, 30, false), steepest = secondsTo(30, 35, true);
    std::cerr << "0 to 50 km/h: " << usual << " s, boosted to 100: " << hundred << " s; up 30 degrees to 50: " << steep
              << " s, up 35 degrees boosted to 30: " << steepest << " s\n";
    CHECK(usual < 3 && hundred < 5 && steep < 10 && steepest < 20);
    CHECK(roughGround(.6, true) == EXIT_SUCCESS && roughGround(1.0, false) == EXIT_SUCCESS);
    return EXIT_SUCCESS;
}
}

int main()
{
    if (ridingTests() != EXIT_SUCCESS || powerTests() != EXIT_SUCCESS) return EXIT_FAILURE;
    World world;
    CHECK(world.addBox({0,-.5,0},{80,.5,80},false));
    VehicleCollisionShape bike;
    bike.motorcycle = true;
    bike.chassisCenter = {0,.025,.053};
    bike.chassisHalfExtent = {.30,.37,.62};
    bike.wheels[0] = {{0,-.391,-.792},.363,.09};
    bike.wheels[1] = {{0,-.407,.808},.347,.125};
    bike.characterBoxes = {{{0,.464,-.347},{.45,.09,.13},0}};
    BodyState starting;
    starting.center = {0,1.0,0};
    const auto body = world.addDynamicVehicleBody(bike,starting,320);
    CHECK(body != 0);

    // Keep an ordinary four-wheel vehicle in the same Jolt world. The
    // fixed-step driver must dispatch to the correct controller for each.
    VehicleCollisionShape sherp;
    sherp.chassisCenter = {0,.30,0};
    sherp.chassisHalfExtent = {.6,.75,1.5};
    sherp.wheels = {{{{-.9,-.30,-1.3},.7,.35},{{.9,-.30,-1.3},.7,.35},
                     {{-.9,-.30,1.3},.7,.35},{{.9,-.30,1.3},.7,.35}}};
    BodyState other;
    other.center = {8,1.25,0};
    const auto car = world.addDynamicVehicleBody(sherp,other,1500);
    CHECK(car != 0);
    for (int i=0;i<240;++i) CHECK(world.advance(1.0/60));
    BodyState parked;
    VehicleWheelStates wheels;
    CHECK(world.bodyState(body,parked) && world.vehicleWheelStates(body,wheels));
    CHECK(wheels[0].grounded && wheels[1].grounded);
    CHECK(!wheels[2].grounded && !wheels[3].grounded);
    CHECK(parked.axisY.y>.90 && parked.center.y>.45 && parked.center.y<1.10);
    VehicleDriveState drive;
    CHECK(world.vehicleDriveState(car,drive) && !world.vehicleDriveState(body,drive));

    // Character approaches the side of the solid parked chassis; it must
    // neither pass through the bike nor be moved by an invisible fourth wheel.
    const auto character = world.addCharacter({-2,.03,0});
    CHECK(character);
    CHECK(world.setCharacterVelocity(character,{1.5,0,0}));
    for (int i=0;i<100;++i) CHECK(world.advance(1.0/60));
    CharacterState player;
    CHECK(world.characterState(character,player));
    CHECK(world.bodyState(body,parked));
    CHECK(player.feet.x-parked.center.x<-.30 && player.feet.x>-1.6);
    CHECK(world.removeCharacter(character));

    world.parkVehicles();
    for (int i=0;i<180;++i) CHECK(world.advance(1.0/60));
    CHECK(world.bodyState(body,parked));
    CHECK(world.setVehicleDriveInput(body,{1,0,false}));
    bool spun = false;
    for (int i=0;i<120;++i)
    {
        CHECK(world.advance(1.0/60));
        CHECK(world.vehicleWheelStates(body,wheels));
        spun = spun || std::abs(wheels[1].angularVelocity)>.1;
    }
    BodyState riding;
    CHECK(world.bodyState(body,riding));
    const double forwardDistance = (parked.center.x-riding.center.x)*parked.axisZ.x
        +(parked.center.z-riding.center.z)*parked.axisZ.z;
    CHECK(spun && forwardDistance>.5);
    CHECK(riding.axisY.y>.65);

    // Steering should affect only the front wheel; the rear is driven.
    CHECK(world.setVehicleDriveInput(body,{.3,.4,false}));
    for (int i=0;i<15;++i) CHECK(world.advance(1.0/60));
    CHECK(world.vehicleWheelStates(body,wheels));
    CHECK(std::abs(wheels[0].steerAngle)>.001 && std::abs(wheels[1].steerAngle)<.001);
    CHECK(world.setVehicleDriveInput(body,{-1,0,false}));
    for (int i=0;i<180;++i) CHECK(world.advance(1.0/60));
    world.parkVehicles();
    for (int i=0;i<60;++i) CHECK(world.advance(1.0/60));
    CHECK(world.bodyState(body,riding));
    CHECK(std::hypot(riding.linearVelocity.x,riding.linearVelocity.z)<.7);
    CHECK(world.remove(body) && !world.vehicleWheelStates(body,wheels));
    CHECK(world.vehicleDriveState(car,drive));
    CHECK(world.remove(car));
    return EXIT_SUCCESS;
}
