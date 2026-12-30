#ifndef MAP_GLOBE_POSTURE_H
#define MAP_GLOBE_POSTURE_H

#include <algorithm>
#include <cmath>

// How somebody on foot moves on.
enum class MapGlobeStance { Upright, AllFours, Prone };

// The way between the stances: down onto hands and knees first, from there flat
// on the ground, and back the same way.
class MapGlobePosture
{
public:
    static constexpr double DownSeconds = 0.75;
    static constexpr double FlatSeconds = 0.6;

    // Returns true if anything changed.
    bool advance(MapGlobeStance stance, double seconds)
    {
        if (!std::isfinite(seconds) || seconds <= 0.0)
            return false;
        const double down_before = this->down, flat_before = this->flat;
        const bool flat_wanted = stance == MapGlobeStance::Prone && this->down > 0.7;
        const bool down_wanted = stance != MapGlobeStance::Upright || this->flat > 0.35;
        this->flat = std::clamp(this->flat + (flat_wanted ? seconds : -seconds) / FlatSeconds, 0.0, 1.0);
        this->down = std::clamp(this->down + (down_wanted ? seconds : -seconds) / DownSeconds, 0.0, 1.0);
        return this->down != down_before || this->flat != flat_before;
    }
    void settle(MapGlobeStance stance)
    {
        this->down = stance == MapGlobeStance::Upright ? 0.0 : 1.0;
        this->flat = stance == MapGlobeStance::Prone ? 1.0 : 0.0;
    }
    // 0 upright, 1 on the ground; of that 0 on hands and knees, 1 flat.
    double low() const { return smooth(this->down); }
    double flatness() const { return smooth(this->flat); }

private:
    static double smooth(double t) { return t * t * (3.0 - 2.0 * t); }
    double down = 0.0;
    double flat = 0.0;
};

#endif // MAP_GLOBE_POSTURE_H
