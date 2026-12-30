#ifndef MAP_GLOBE_COMPANION_H
#define MAP_GLOBE_COMPANION_H

#include "map/render/map_globe_posture.h"
#include "map/render/map_globe_walking_motion.h"

#include <deque>
#include <vector>

// How the companion follows the player on foot: along his track, so around
// what he went around, at his pace, crouching and crawling when he does. Works in any
// level metric coordinates that keep still; independent of physics and drawing.
class MapGlobeCompanion
{
public:
    // Starts to walk beyond FollowM and stops within RestM.
    static constexpr double FollowM = 3.2;
    static constexpr double RestM = 2.0;
    // Too near: steps aside.
    static constexpr double PersonalM = 0.9;
    static constexpr double BesideOthersM = 1.05;
    // Beyond this he has lost touch and turns up near the player instead.
    static constexpr double LostM = 60.0;
    static constexpr double FastestMps = 8.5;
    // Crouched, but in a hurry to stay close.
    static constexpr double FastestCrouchedMps = 2.4;
    static constexpr double FastestAllFoursMps = 1.7;
    static constexpr double FastestProneMps = 1.4;

    struct Point
    {
        double x = 0.0;
        double y = 0.0;
        double height = 0.0;
    };
    struct Senses
    {
        Point player;
        Point self;
        bool player_crouched = false;
        bool self_airborne = false;
        // Those with a higher rank stop a little farther away.
        int rank = 0;
        // Other companions, to keep apart from.
        std::vector<Point> others;
        MapGlobeStance player_stance = MapGlobeStance::Upright;
    };
    struct Decision
    {
        double x_mps = 0.0;
        double y_mps = 0.0;
        bool crouch = false;
        MapGlobeStance stance = MapGlobeStance::Upright;
        bool jump = false;
        bool lost = false; // cannot get there on foot
    };
    // Placed anew: forgets the track.
    void reset();
    Decision advance(const Senses &senses, double seconds);

private:
    std::deque<Point> track; // of the player, oldest first
    bool following = false;
    bool aside = false;
    bool crowded = false;
    bool crouched = false;
    MapGlobeStance stance = MapGlobeStance::Upright;
    double crouch_delay_s = 0.0;
    double player_x_mps = 0.0;
    double player_y_mps = 0.0;
    double x_mps = 0.0;
    double y_mps = 0.0;
    double hindered_s = 0.0;
    double until_jump_s = 0.0;
    Point last_player;
    Point last_self;
    bool known = false;
};

#endif // MAP_GLOBE_COMPANION_H
