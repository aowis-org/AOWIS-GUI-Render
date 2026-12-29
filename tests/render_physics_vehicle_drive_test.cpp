#include "physics/physics_world.h"
#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <iostream>
#include <limits>
#include <string_view>

using namespace aowis::physics;
#define CHECK(condition) do { if (!(condition)) { \
    std::cerr << "Vehicle drive failed at line " << __LINE__ << ": " << #condition << '\n'; \
    return EXIT_FAILURE; \
} } while (false)

namespace {
constexpr double dt = 1.0/60.0;
constexpr double degrees = 57.29577951308232;
double dot(const Vector &a, const Vector &b) { return a.x*b.x + a.y*b.y + a.z*b.z; }

// Motion in the vehicle's own axes; yaw is positive to the right.
struct Sample {
    double forward = 0, side = 0, yaw = 0;
    VehicleDriveState drive;
    BodyState body;
};

struct Rig {
    World world;
    World::Body vehicle = 0;
    bool ok = true;

    Rig(const VehicleCollisionShape &shape, double slopeDegrees)
    {
        // Uphill is straight ahead (-Z).
        // Large enough for half a minute of boosted driving.
        constexpr double size = 1000.0;
        const double rise = size * std::tan(slopeDegrees / degrees);
        this->ok = this->world.addTerrainMesh({},
            {{-size,rise,-size},{-size,-rise,size},{size,-rise,size},{size,rise,-size}}, {0,1,2,0,2,3}) != 0;
        BodyState initial;
        initial.center = {0,1.4,0};
        this->vehicle = this->world.addDynamicVehicleBody(shape,initial,1500);
        this->ok = this->ok && this->vehicle != 0;
        for (int i=0; i<240; ++i) this->ok = this->world.advance(dt) && this->ok;
    }
    Sample step(const VehicleDriverInput &input)
    {
        Sample sample;
        this->ok = this->world.setVehicleDriveInput(this->vehicle,input) && this->world.advance(dt) &&
            this->world.bodyState(this->vehicle,sample.body) &&
            this->world.vehicleDriveState(this->vehicle,sample.drive) && this->ok;
        sample.forward = -dot(sample.body.linearVelocity,sample.body.axisZ);
        sample.side = dot(sample.body.linearVelocity,sample.body.axisX);
        sample.yaw = -dot(sample.body.angularVelocity,sample.body.axisY);
        return sample;
    }
    Sample drive(const VehicleDriverInput &input, double seconds)
    {
        Sample sample;
        for (int i=0; i<int(std::lround(seconds/dt)); ++i) sample = step(input);
        return sample;
    }
};
}

int main(int argc, char **argv)
{
    const bool compact = argc == 2 && std::string_view(argv[1]) == "--compact";
    CHECK(argc == 1 || compact);
    // A long, narrow stress fixture, and the SHERP's own axle positions.
    VehicleCollisionShape shape;
    shape.chassisCenter = {0,0.25,0};
    shape.chassisHalfExtent = {0.6,0.75,1.8};
    for (std::size_t i=0; i<shape.wheels.size(); ++i) {
        const double x = i%2 == 0 ? -1.0 : 1.0, z = i<2 ? -1.0 : 1.0;
        shape.wheels[i] = compact ? WheelCollisionShape{{0.95*x,-0.3,0.90*z},0.8,0.30}
                                  : WheelCollisionShape{{0.90*x,-0.3,1.30*z},0.7,0.35};
    }
    if (compact) {
        shape.chassisCenter.y = 0.45;
        shape.chassisHalfExtent.z = 1.5;
    }
    std::cerr << (compact ? "Compact" : "Long-wheelbase") << " rig\n";

    // --- Invalid requests, parking, straight driving, coasting -----------
    {
        Rig rig(shape,0);
        CHECK(rig.ok);
        const double nan = std::numeric_limits<double>::quiet_NaN();
        CHECK(!rig.world.setVehicleDriveInput(rig.vehicle,{2,0}));
        CHECK(!rig.world.setVehicleDriveInput(rig.vehicle,{0,nan}));
        CHECK(!rig.world.setVehicleDriveInput(rig.vehicle+100,{1,0}));
        Sample now = rig.drive({},1);
        CHECK(now.drive.parked && now.drive.levers.leftBrake == 1);
        const BodyState start = now.body;
        // Pulls away without spinning its wheels and without drifting off.
        for (int i=0; i<240; ++i) {
            now = rig.step({1,0});
            CHECK(now.drive.leftMps - now.forward < 0.15*std::abs(now.forward) + 0.6);
            CHECK(std::abs(now.drive.leftMps-now.drive.rightMps) < 0.05);
        }
        CHECK(now.forward > 6 && std::abs(now.side) < 0.1 && std::abs(now.yaw) < 0.03);
        CHECK(std::abs(now.body.center.x-start.center.x) < 0.5);
        VehicleWheelStates wheels;
        CHECK(rig.world.vehicleWheelStates(rig.vehicle,wheels));
        CHECK(std::abs(wheels[0].angularVelocity-wheels[2].angularVelocity) < 0.01);
        // Releasing the key slows down gradually, then holds.
        const double released = now.forward;
        now = rig.drive({},1);
        CHECK(now.forward < released-0.8 && now.forward > released-2.0);
        now = rig.drive({},8);
        CHECK(std::abs(now.forward) < 0.02 && now.drive.levers.leftBrake == 1);
        // Reverse, then brake against the motion before going forward.
        now = rig.drive({-1,0},3);
        CHECK(now.forward < -3);
        now = rig.drive({1,0},0.4);
        CHECK(now.drive.levers.throttle < 0.1 && now.drive.levers.leftBrake > 0.5);
        now = rig.drive({1,0},3);
        CHECK(now.forward > 2);
        // The emergency stop is much shorter.
        rig.world.parkVehicles();
        now = rig.drive({},2);
        CHECK(now.drive.parked && std::abs(now.forward) < 0.05);
        CHECK(rig.ok && rig.world.remove(rig.vehicle));
        CHECK(!rig.world.vehicleDriveState(rig.vehicle,now.drive));
        CHECK(!rig.world.setVehicleDriveInput(rig.vehicle,{1,0}));
        CHECK(rig.world.advance(dt));
    }

    // --- Full steering at top speed, both ways ----------------------------
    // This used to speed the outside wheels up from 9 to 14 m/s, snap into
    // 100 deg/s and slide on sideways.
    for (const double turn : {1.0,-1.0}) {
        Rig rig(shape,0);
        Sample now = rig.drive({1,0},4);
        const double entry = now.forward;
        const double entryTread = std::max(now.drive.leftMps,now.drive.rightMps);
        CHECK(rig.ok && entry > 7);
        double peakYaw = 0, peakSide = 0, peakJump = 0, previousYaw = now.yaw, heading = 0;
        double radius = 0;
        for (int i=0; i<240; ++i) {
            now = rig.step({1,turn});
            const double outside = turn > 0 ? now.drive.leftMps : now.drive.rightMps;
            const double inside = turn > 0 ? now.drive.rightMps : now.drive.leftMps;
            CHECK(outside < entryTread + 0.3);  // steering never drives it faster
            CHECK(inside > -0.05);              // no counter-rotation
            if (i >= 20) CHECK(now.yaw*turn > 0.1);
            peakYaw = std::max(peakYaw,std::abs(now.yaw));
            peakSide = std::max(peakSide,std::abs(now.side));
            peakJump = std::max(peakJump,std::abs(now.yaw-previousYaw)/dt);
            previousYaw = now.yaw;
            heading += now.yaw*dt;
            radius = std::hypot(now.forward,now.side)/std::abs(now.yaw);
            if (i == 40) CHECK(radius > 9); // wide while still fast
        }
        std::cerr << "Full turn from " << entry << " m/s: peak yaw " << peakYaw*degrees
                  << " deg/s, peak side " << peakSide << " m/s, peak yaw acceleration " << peakJump
                  << " rad/s2, heading " << heading*degrees << " deg; settles at " << now.forward
                  << " m/s, radius " << radius << " m\n";
        CHECK(heading*turn > 1.5 && peakYaw < 1.3);
        CHECK(peakSide < 2.0 && peakJump < 6.0);
        CHECK(now.forward > 3 && radius > 3.5 && radius < 12);
        // Releasing the steering straightens out without touching a brake.
        double travel = 0;
        for (int i=0; i<60; ++i) {
            now = rig.step({1,0});
            CHECK(std::max(now.drive.levers.leftBrake,now.drive.levers.rightBrake) < 0.8);
            if (i >= 12) CHECK(now.drive.levers.leftBrake == 0 && now.drive.levers.rightBrake == 0);
            travel += now.yaw*dt;
        }
        std::cerr << "Release: turns on by " << travel*degrees << " deg, " << now.forward << " m/s\n";
        CHECK(std::abs(travel)*degrees < 15 && std::abs(now.yaw) < 0.05);
        CHECK(std::abs(now.side) < 0.5 && now.forward > 3);
        // A short tap changes the heading a little and nothing else.
        rig.drive({1,0},3);
        double tap = 0;
        for (int i=0; i<84; ++i) tap += rig.step({1,i<24 ? turn : 0.0}).yaw*dt;
        CHECK(tap*turn*degrees > 1 && tap*turn*degrees < 20);
        CHECK(rig.ok);
    }

    // --- Steering alone: pivot about the inside wheels ---------------------
    for (const double turn : {1.0,-1.0}) {
        Rig rig(shape,0);
        rig.drive({0,turn},1.5);
        double slowest = 10, fastest = 0;
        Sample now;
        for (int i=0; i<180; ++i) {
            now = rig.step({0,turn});
            slowest = std::min(slowest,now.yaw*turn);
            fastest = std::max(fastest,now.yaw*turn);
            CHECK(now.drive.leftMps > -0.05 && now.drive.rightMps > -0.05);
        }
        const double radius = std::hypot(now.forward,now.side)/std::abs(now.yaw);
        std::cerr << "Pivot " << slowest*degrees << " to " << fastest*degrees << " deg/s, radius "
                  << radius << " m\n";
        CHECK(slowest*degrees > 15 && fastest*degrees < 60 && fastest-slowest < 0.25*fastest);
        CHECK(radius < 3.5);
        now = rig.drive({},1);
        CHECK(std::abs(now.yaw) < 0.02 && std::abs(now.forward) < 0.02);
        CHECK(rig.ok);
    }
    // Turning while coasting, and in reverse (same key, same inside wheels).
    {
        Rig rig(shape,0);
        rig.drive({1,0},2.5);
        double heading = 0;
        for (int i=0; i<90; ++i) heading += rig.step({0,1}).yaw*dt;
        CHECK(heading*degrees > 20);
        rig.drive({},4);
        rig.drive({-1,0},3);
        heading = 0;
        for (int i=0; i<120; ++i) {
            const Sample now = rig.step({-1,1});
            heading += now.yaw*dt;
            CHECK(std::abs(now.yaw) < 1.6);
        }
        CHECK(heading*degrees < -20);
        CHECK(rig.ok);
    }

    // --- Boost: about twice as fast, and still no spin -----------------------
    {
        Rig rig(shape,0);
        const double normal = rig.drive({1,0},8).forward;
        Sample now = rig.drive({1,0,true},9);
        std::cerr << "Top speed " << normal*3.6 << " km/h, boosted " << now.forward*3.6 << " km/h\n";
        CHECK(normal > 8 && normal < 9);
        CHECK(now.forward > 1.85*normal && now.forward < 2.1*normal);
        for (int i=0; i<240; ++i) {
            now = rig.step({1,(i/60)%2 == 0 ? 1.0 : -1.0,true});
            CHECK(std::abs(now.yaw) < 0.6 && std::abs(now.side) < 4 && now.body.axisY.y > 0.98);
        }
        // Releasing the boost slows down without the brakes.
        rig.drive({1,0,true},4);
        for (int i=0; i<600; ++i) {
            now = rig.step({1,0,false});
            CHECK(now.drive.levers.leftBrake == 0 && now.drive.levers.rightBrake == 0);
        }
        CHECK(std::abs(now.forward-normal) < 0.5);
        now = rig.drive({-1,0,true},9);
        CHECK(now.forward < -8 && now.forward > -10.5);
        // Shift by itself is not a drive request.
        rig.drive({},10);
        now = rig.drive({0,0,true},2);
        CHECK(std::abs(now.forward) < 0.02 && now.drive.levers.leftBrake == 1);
        CHECK(rig.ok);
    }

    // --- Slopes -------------------------------------------------------------
    for (const double slope : {20.0,-20.0}) {
        Rig rig(shape,slope);
        Sample now = rig.drive({1,0},2);
        CHECK(now.forward > 1);
        now = rig.drive({},12);
        CHECK(std::abs(now.forward) < 0.02);
        const BodyState held = now.body;
        now = rig.drive({},5);
        CHECK(std::hypot(now.body.center.x-held.center.x,now.body.center.z-held.center.z) < 0.02);
        CHECK(rig.ok);
    }

    // Rebuilding a local physics world preserves the wheel spin phase,
    // but contacts and spring state are recomputed by the new constraint.
    {
        World world;
        VehicleWheelStates retained{};
        for (std::size_t i=0; i<retained.size(); ++i)
            retained[i].rotationAngle = 0.4 + double(i);
        const World::Body restored = world.addDynamicVehicleBody(shape,{},1500,&retained);
        CHECK(restored != 0);
        VehicleWheelStates result;
        CHECK(world.vehicleWheelStates(restored,result));
        for (std::size_t i=0; i<result.size(); ++i)
            CHECK(std::abs(result[i].rotationAngle-retained[i].rotationAngle) < 1e-5);
        CHECK(world.remove(restored));
    }
    return EXIT_SUCCESS;
}
