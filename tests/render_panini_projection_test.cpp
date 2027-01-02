#include "map/render/map_panini_projection.h"

#include <cmath>
#include <cstdio>

namespace
{
int failures = 0;
void check(bool ok, const char *what, double value = 0.0)
{
    if (ok)
        return;
    std::fprintf(stderr, "FAIL: %s (%.6f)\n", what, value);
    ++failures;
}
}

int main()
{
    const double tangent = std::tan(0.5 * 70.0 * 3.14159265358979 / 180.0);
    const MapPaniniProjection plain = MapPaniniProjection::make(tangent, 16.0 / 9.0, 0.0);
    check(std::abs(plain.magnification() - 1.0) < 1e-9, "without strength the ordinary picture", plain.magnification());
    for (const double x : {-1.0, -0.4, 0.0, 0.7})
        check(std::abs(plain.source(x, 0.5).first - x) < 1e-9 && std::abs(plain.source(x, 0.5).second - 0.5) < 1e-9, "point by point", x);

    for (const double aspect : {0.6, 16.0 / 9.0, 3.5})
        for (const double strength : {0.2, 1.0})
        {
            const MapPaniniProjection bent = MapPaniniProjection::make(tangent, aspect, strength);
            check(bent.magnification() >= 1.0 && bent.source_x < 2.75, "a wider picture, within the limit", bent.source_x);
            check(bent.screen_y <= tangent + 1e-9, "the middle is not smaller than before", bent.screen_y);
            if (aspect < 2.0)
                check(std::abs(bent.screen_y - tangent) < 1e-9, "but as large", bent.screen_y);
            double before = -2.0;
            for (int i = 0; i <= 40; ++i)
            {
                const double x = -1.0 + i / 20.0;
                const std::pair<double, double> top = bent.source(x, 1.0), middle = bent.source(x, 0.0);
                check(std::abs(top.first) <= 1.0 + 1e-9 && std::abs(top.second) <= 1.0 + 1e-9, "inside the picture", x);
                check(top.first > before && middle.second == 0.0, "in order, and the horizon stays level", x);
                check(std::abs(top.first - middle.first) < 1e-12, "upright lines stay upright", x);
                // And lines through the middle straight.
                const double tilt = std::abs(x) > 1e-9 ? top.second * bent.source_y / (top.first * bent.source_x) : 0.0;
                check(std::abs(x) < 1e-9 || std::abs(tilt - bent.screen_y / (x * bent.screen_x)) < 1e-6, "lines through the middle", x);
                before = top.first;
            }
            check(std::abs(bent.source(1.0, 1.0).first - 1.0) < 1e-9 && std::abs(bent.source(1.0, 1.0).second - 1.0) < 1e-9, "corner to corner");
        }
    // Just at the edge a ball is hardly wider than in the middle: it was 2.9 times as wide.
    const MapPaniniProjection wide = MapPaniniProjection::make(tangent, 16.0 / 9.0, 1.0);
    const double angle = std::atan(wide.source(0.98, 0.0).first * wide.source_x), next = std::atan(wide.source(0.99, 0.0).first * wide.source_x);
    const double stretched = 0.01 * wide.screen_x / (next - angle);
    check(stretched < 1.5, "hardly stretched at the edge", stretched);
    if (failures == 0)
        std::puts("Panini projection: ok");
    return failures == 0 ? 0 : 1;
}
