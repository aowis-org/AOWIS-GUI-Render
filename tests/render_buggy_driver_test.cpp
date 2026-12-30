#include "physics/buggy_driver.h"
#include <cstdlib>
#include <iostream>

using namespace aowis::physics;
#define CHECK(x) do { if (!(x)) { std::cerr << "Buggy driver failed: " << #x << '\n'; return EXIT_FAILURE; } } while(false)

int main()
{
    BuggyDriver driver;
    CHECK(driver.parked());
    auto controls = driver.advance({},{0},1.0/60);
    CHECK(controls.brake == 1 && controls.hold == 1);
    controls = driver.advance({1,1},{0},.1);
    CHECK(!driver.parked() && controls.throttle == 1 && controls.brake == 0 && controls.steer > .29f && controls.steer < .31f);
    controls = driver.advance({1,1},{20},1);
    // At 72 km/h only as far as the tyres can use: a few degrees.
    CHECK(controls.steer > .15f && controls.steer < .30f);
    // Steers into a slide, against the key, and eases off before spinning round.
    BuggyDriver drifting;
    controls = drifting.advance({1,1},{12,0},1);
    CHECK(controls.steer > 0 && controls.throttle == 1);
    controls = drifting.advance({1,1},{12,-.45},1);
    CHECK(controls.steer < -.3f && controls.throttle > 0 && controls.throttle < 1);
    controls = drifting.advance({1,1},{12,-.70},1);
    CHECK(controls.steer < -.5f && controls.throttle == 0);
    controls = driver.advance({1,0},{25},1);
    CHECK(controls.throttle == 0 && controls.brake > 0);
    controls = driver.advance({1,0,true},{25},1);
    CHECK(controls.throttle > 0 && controls.brake == 0);
    controls = driver.advance({-1,0},{12},1);
    CHECK(controls.throttle == 0 && controls.brake == 1);
    controls = driver.advance({-1,0},{0},1);
    CHECK(controls.throttle == -1 && controls.brake == 0);
    controls = driver.advance({-1,0},{-7},1);
    CHECK(controls.throttle == 0 && controls.brake > 0);
    controls = driver.advance({},{5},1);
    CHECK(!driver.parked() && controls.throttle == 0 && controls.hold == 0);
    controls = driver.advance({},{.1},1);
    CHECK(driver.parked() && controls.hold == 1 && controls.brake == 1);
    // Handbrake: rear wheels only, never against the engine.
    controls = driver.advance({1,0,false,true},{10},.1);
    CHECK(controls.hold == 1 && controls.throttle == 0 && controls.brake == 0);
    // Left while still rolling: the brakes stay on until it is driven again.
    driver.park();
    controls = driver.advance({},{10},.1);
    CHECK(driver.parked() && controls.brake == 1 && controls.hold == 1);
    controls = driver.advance({1,0},{10},.1);
    CHECK(!driver.parked() && controls.hold == 0 && controls.throttle > 0);
    return EXIT_SUCCESS;
}
