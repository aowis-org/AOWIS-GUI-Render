#ifndef MAP_GLOBE_EXERTION_H
#define MAP_GLOBE_EXERTION_H

// How much somebody on foot has to breathe: what he does drives it, he gets his
// breath back at rest. Independent of physics, input and the GPU.
class MapGlobeExertion
{
public:
    struct Work
    {
        double speed_mps = 0.0;
        double climb_mps = 0.0; // upwards, also by jumping
        double low = 0.0;       // 1 crawling
        bool airborne = false;
        bool may_rest = true;   // upright and free to lean on his knees
    };
    static constexpr double CalmPerMinute = 13.0;
    static constexpr double HeaviestPerMinute = 44.0;

    void advance(double seconds, const Work &work);
    // Not in step with others.
    void startLater(double seconds);

    // How heavily he breathes, 0 at rest to 1 as heavily as he can.
    double level() const;
    // 0 fresh to 1 cannot go on; takes most of a minute of running flat out.
    double exhaustion() const { return this->debt; }
    double breathsPerMinute() const;
    // Air in the chest, 0 to 1, times how deep the breath is.
    double breath() const;
    double depth() const;
    // Out of breath and standing still: 1 bent over, hands on the knees; then
    // 1 upright, hands on the hips, until he has recovered.
    double onKnees() const { return eased(this->knees); }
    double onHips() const { return eased(this->hips); }

private:
    enum class Rest { None, Knees, Hips };
    static double eased(double share) { return share * share * (3.0 - 2.0 * share); }
    double load = 0.0;
    double debt = 0.0;
    double climb = 0.0;
    double phase = 0.0;
    double still_s = 0.0;
    bool jumped = false;
    Rest rest = Rest::None;
    double knees = 0.0;
    double hips = 0.0;
};

#endif // MAP_GLOBE_EXERTION_H
