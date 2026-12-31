#ifndef MAP_GLOBE_STROLLER_H
#define MAP_GLOBE_STROLLER_H

#include "map/render/map_globe_companion.h"

#include <optional>
#include <random>
#include <vector>

// Somebody who is left to himself: stands about, strolls to places near where he
// was left, walks up to others and stays with them for a while. Any level
// metric coordinates that keep still; independent of physics and drawing.
class MapGlobeStroller
{
public:
    // Never farther from home than this, apart from being pushed.
    static constexpr double RadiusM = 15.0;
    static constexpr double PaceMps = 1.25;
    // Looks for company within this distance and stops so far from it.
    static constexpr double CompanyM = 12.0;
    static constexpr double TalkingM = 1.4;

    using Point = MapGlobeCompanion::Point;
    struct Senses
    {
        Point self;
        Point home;
        Point player;
        std::vector<Point> others;
    };
    struct Decision
    {
        double x_mps = 0.0;
        double y_mps = 0.0;
        std::optional<Point> look; // to turn to while standing
    };
    explicit MapGlobeStroller(unsigned seed = 1) : random(seed) {}
    Decision advance(const Senses &senses, double seconds);

private:
    double between(double least, double most);
    void rest(double least_s, double most_s);
    std::minstd_rand random;
    bool walking = false;
    bool visiting = false;
    Point goal;
    double wait_s = 0.0;
    bool known = false;
    Point last_self;
    double hindered_s = 0.0;
    double x_mps = 0.0;
    double y_mps = 0.0;
};

#endif // MAP_GLOBE_STROLLER_H
