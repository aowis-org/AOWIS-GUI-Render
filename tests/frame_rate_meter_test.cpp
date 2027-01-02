#include "map/core/map_frame_rate_meter.h"

#include <cmath>
#include <cstdio>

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
}

int main()
{
    MapFrameRateMeter meter;
    double now = 100.0;
    meter.presented(now);
    check(!meter.reading(), "nothing to show after one frame");
    for (int i = 0; i < 60; ++i)
        meter.presented(now += 1.0 / 60.0);
    check(meter.reading() && std::abs(meter.reading()->frames_per_second - 60.0) < 0.01
              && std::abs(meter.reading()->average_ms - 1000.0 / 60.0) < 0.01
              && std::abs(meter.reading()->slowest_ms - 1000.0 / 60.0) < 0.01, "an even 60 Hz");

    // One late frame among fast ones: in the slowest, hardly in the average.
    for (int i = 0; i < 99; ++i)
        meter.presented(now += i == 30 ? 0.05 : 0.005);
    check(meter.reading() && std::abs(meter.reading()->slowest_ms - 50.0) < 0.01
              && meter.reading()->average_ms < 6.0, "the slowest frame stands out");
    for (int i = 0; i < 200; ++i)
        meter.presented(now += 0.005);
    check(std::abs(meter.reading()->slowest_ms - 5.0) < 0.01, "and is forgotten again");

    // Slower than the window: every frame is a reading.
    meter.presented(now += 2.0);
    meter.presented(now += 2.0);
    check(std::abs(meter.reading()->frames_per_second - 0.5) < 0.01, "a very slow picture");

    meter.reset();
    check(!meter.reading(), "nothing after a pause");
    meter.presented(now += 60.0);
    for (int i = 0; i < 40; ++i)
        meter.presented(now += 0.02);
    check(std::abs(meter.reading()->slowest_ms - 20.0) < 0.01, "the pause is no frame");
    meter.presented(now);
    meter.presented(NAN);
    check(std::isfinite(meter.reading()->frames_per_second), "times that make no sense are ignored");
    if (failures == 0)
        std::puts("frame rate meter ok");
    return failures == 0 ? 0 : 1;
}
