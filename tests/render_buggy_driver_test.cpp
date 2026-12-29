#include "physics/buggy_driver.h"
#include <cstdlib>
#include <iostream>

using namespace aowis::physics;
#define CHECK(x) do { if (!(x)) { std::cerr << "Buggy driver failed: " << #x << '\n'; return EXIT_FAILURE; } } while(false)

int main()
{
    BuggyDriver driver;
    CHECK(driver.parked());
    auto controls = driver.advance({},0,1.0/60);
    CHECK(controls.brake == 1 && controls.hold == 1);
    controls = driver.advance({1,1},0,.1);
    CHECK(!driver.parked() && controls.throttle == 1 && controls.brake == 0 && controls.steer > .29f && controls.steer < .31f);
    controls = driver.advance({1,1},20,1);
    CHECK(controls.steer > 0 && controls.steer < .1f);
    controls = driver.advance({1,0},25,1);
    CHECK(controls.throttle == 0 && controls.brake > 0);
    controls = driver.advance({1,0,true},25,1);
    CHECK(controls.throttle > 0 && controls.brake == 0);
    controls = driver.advance({-1,0},12,1);
    CHECK(controls.throttle == 0 && controls.brake == 1);
    controls = driver.advance({-1,0},0,1);
    CHECK(controls.throttle == -1 && controls.brake == 0);
    controls = driver.advance({-1,0},-7,1);
    CHECK(controls.throttle == 0 && controls.brake > 0);
    controls = driver.advance({},5,1);
    CHECK(!driver.parked() && controls.throttle == 0 && controls.hold == 0);
    controls = driver.advance({},.1,1);
    CHECK(driver.parked() && controls.hold == 1 && controls.brake == 1);
    driver.park();
    CHECK(driver.parked());
    return EXIT_SUCCESS;
}
