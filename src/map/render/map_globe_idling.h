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

    // Chosen by somebody: over everything else, once or until stop(). Begins as soon
    // as he is free and ends as soon as he is not.
    void play(int clip, bool repeats);
    void stop();
    bool playing() const { return this->asked.clip >= 0; }
    // The clip, or -1; no longer while it fades.
    int animation() const { return this->asked_ending ? -1 : this->asked.clip; }

    // To be blended one after the other over the pose that he otherwise has.
    struct Layer
    {
        int clip = -1;
        double seconds = 0.0; // into it
        double share = 0.0;
    };
    std::array<Layer, 5> layers() const;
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
    void advanceAsked(double seconds, bool free);
    int chosen(const std::vector<MapGlobeFigureConfig::Choice> &choices, int not_again);
    double within(const MapGlobeFigureConfig::Range &range);
    double duration(int clip) const { return this->durations[std::size_t(clip)]; }

    MapGlobeFigureConfig config;
    std::vector<double> durations;
    std::minstd_rand random;
    double at_it = 0.0; // 1 while free, gradually
    Playing resting, before; // the last one until he has gone over
    Playing made;
    Playing asked, asked_before; // the last one until the next has begun
    bool asked_repeats = false;
    bool asked_begun = false;
    bool asked_ending = false;
    double asked_waiting_s = 0.0;
    int made_last = -1;
    bool ending = false;
    double rest_left_s = 0.0;
    double gesture_left_s = 0.0;
};

#endif // MAP_GLOBE_IDLING_H
