#ifndef MAP_FRAME_RATE_METER_H
#define MAP_FRAME_RATE_METER_H

#include <algorithm>
#include <cmath>
#include <optional>

// Frame rate for a display: averages over half a second, so that the numbers
// stay readable, and keeps the slowest frame, which the average would hide.
class MapFrameRateMeter
{
public:
    struct Reading
    {
        double frames_per_second = 0.0;
        double average_ms = 0.0;
        double slowest_ms = 0.0;
    };
    static constexpr double WindowSeconds = 0.5;

    // After a pause: what lies before it does not count.
    void reset() { *this = MapFrameRateMeter(); }

    // A frame was presented at this time [s], of any clock that runs evenly.
    void presented(double time_s)
    {
        if (!std::isfinite(time_s))
            return;
        const double seconds = this->last_s ? time_s - *this->last_s : 0.0;
        this->last_s = time_s;
        if (seconds <= 0.0)
            return;
        ++this->frames;
        this->total_s += seconds;
        this->slowest_s = std::max(this->slowest_s, seconds);
        // Not quite: an even 60 Hz would otherwise need one frame more or less by rounding.
        if (this->total_s < WindowSeconds - 1e-6)
            return;
        this->shown = Reading{this->frames / this->total_s, 1000.0 * this->total_s / this->frames, 1000.0 * this->slowest_s};
        this->frames = 0;
        this->total_s = 0.0;
        this->slowest_s = 0.0;
    }

    // None until the first half second is over.
    const std::optional<Reading> &reading() const { return this->shown; }

private:
    std::optional<double> last_s;
    std::optional<Reading> shown;
    int frames = 0;
    double total_s = 0.0;
    double slowest_s = 0.0;
};

#endif // MAP_FRAME_RATE_METER_H
