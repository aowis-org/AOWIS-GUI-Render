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
    bool chooseGoal(const Senses &senses);
    // How far one can walk in this direction before somebody is in the way.
    static double room(const Senses &senses, double angle, double farthest_m);
    std::minstd_rand random;
    bool walking = false;
    bool visiting = false;
    Point goal;
    double wait_s = 0.0;
    bool known = false;
    Point last_self;
    double hindered_s = 0.0;
    double angle = 0.0; // where he looks to, from x towards y
    double speed_mps = 0.0;
    double around = 0.0; // how far off the straight way, to keep to one side
    double yielding_s = 0.0;
    std::optional<Point> yielded_to;
};

#endif // MAP_GLOBE_STROLLER_H
