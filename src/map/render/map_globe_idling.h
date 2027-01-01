#ifndef MAP_GLOBE_IDLING_H
#define MAP_GLOBE_IDLING_H

#include "map/render/map_globe_figure_config.h"

#include <array>
#include <random>
#include <vector>

// What somebody does while he stands still, as his MapGlobeFigureConfig has it: goes
// from one resting pose into another and makes a gesture now and then. As soon as he
// has something else to do, he stops.
class MapGlobeIdling
{
public:
    // durations: of all clips of the figure [s].
    void use(const MapGlobeFigureConfig &config, std::vector<double> durations);
    // Forgets where it was. Others with another seed do other things.
    void begin(unsigned seed);
    // free: stands still and has nothing else to do.
    void advance(double seconds, bool free);

    // To be blended one after the other over the pose that he otherwise has.
    struct Layer
    {
        int clip = -1;
        double seconds = 0.0; // into it
        double share = 0.0;
    };
    std::array<Layer, 3> layers() const;
    // The gesture, or -1.
    int gesture() const { return this->made.clip; }
    int rest() const { return this->resting.clip; }

private:
    struct Playing
    {
        int clip = -1;
        double seconds = 0.0;
        double share = 0.0;
    };
    int chosen(const std::vector<MapGlobeFigureConfig::Choice> &choices, int not_again);
    double within(const MapGlobeFigureConfig::Range &range);
    double duration(int clip) const { return this->durations[std::size_t(clip)]; }

    MapGlobeFigureConfig config;
    std::vector<double> durations;
    std::minstd_rand random;
    double at_it = 0.0; // 1 while free, gradually
    Playing resting, before; // the last one until he has gone over
    Playing made;
    int made_last = -1;
    bool ending = false;
    double rest_left_s = 0.0;
    double gesture_left_s = 0.0;
};

#endif // MAP_GLOBE_IDLING_H
