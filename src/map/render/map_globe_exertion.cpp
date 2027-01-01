#include "map/render/map_globe_exertion.h"
#include "map/render/map_globe_walking_motion.h"

#include <algorithm>
#include <cmath>
#include <numbers>

namespace
{
// Share of the most he can keep up, by pace: a brisk walk is easy, a fast run more than that.
double demandOf(double speed_mps)
{
    using namespace MapGlobeWalkingMotion;
    constexpr double Walking = 0.20, Running = 1.10;
    return speed_mps < WalkSpeedMps ? Walking * speed_mps / WalkSpeedMps
        : std::lerp(Walking, Running, std::min(1.2, (speed_mps - WalkSpeedMps) / (RunSpeedMps - WalkSpeedMps)));
}

double towards(double value, double wanted, double seconds, double settle_s)
{
    return value + (wanted - value) * (1.0 - std::exp(-seconds / settle_s));
}
}

void MapGlobeExertion::advance(double seconds, const Work &work)
{
    if (!std::isfinite(seconds) || seconds <= 0.0 || !std::isfinite(work.speed_mps) || !std::isfinite(work.climb_mps))
        return;
    seconds = std::min(seconds, 0.25);
    const double speed = std::clamp(work.speed_mps, 0.0, 10.0);
    this->climb = towards(this->climb, work.airborne ? 0.0 : std::clamp(work.climb_mps, -3.0, 3.0), seconds, 0.8);
    double demand = std::lerp(demandOf(speed), 0.5 * speed, std::clamp(work.low, 0.0, 1.0));
    demand = std::min(1.6, demand + (speed > 0.3 ? 0.35 * std::max(0.0, this->climb) : 0.0));
    const bool jumps = work.airborne && work.climb_mps > 3.0;
    if (jumps && !this->jumped)
    {
        this->load = std::min(1.0, this->load + 0.05);
        this->debt = std::min(1.0, this->debt + 0.055);
    }
    this->jumped = work.airborne && (jumps || this->jumped);

    const double wanted = std::min(1.0, demand);
    this->load = towards(this->load, wanted, seconds, wanted > this->load ? 14.0 : 30.0);
    // Above this he lives on credit and has to pay it back.
    constexpr double Lasting = 0.70, SpendS = 18.0, RecoverS = 30.0;
    this->debt += demand > Lasting ? (demand - Lasting) / SpendS * seconds : -(1.0 - demand / Lasting) / RecoverS * seconds;
    this->debt = std::clamp(this->debt, 0.0, 1.0);
    this->phase += breathsPerMinute() / 60.0 * seconds;
    this->phase -= std::floor(this->phase);

    constexpr double BendsAt = 0.62, StraightensAt = 0.45, FreshAt = 0.12;
    const bool still = work.may_rest && !work.airborne && speed < 0.15 && work.low <= 0.0;
    this->still_s = still ? this->still_s + seconds : 0.0;
    if (!still)
        this->rest = Rest::None;
    else if (this->still_s > 0.45)
    {
        if (this->debt > BendsAt)
            this->rest = Rest::Knees;
        else if (this->rest == Rest::Knees ? this->debt < StraightensAt : this->rest == Rest::None && this->debt > 0.5 * (BendsAt + FreshAt))
            this->rest = Rest::Hips;
        if (this->debt < FreshAt)
            this->rest = Rest::None;
    }
    // Takes his time to bend down, but is off at once when he wants to go on.
    const double into = seconds / 1.1, out = seconds / (still ? 1.1 : 0.35);
    this->knees = std::clamp(this->knees + (this->rest == Rest::Knees ? into : -out), 0.0, 1.0);
    this->hips = std::clamp(this->hips + (this->rest == Rest::Hips && this->knees < 0.35 ? into : -out), 0.0, 1.0);
}

void MapGlobeExertion::startLater(double seconds)
{
    this->phase = 0.37 * seconds - std::floor(0.37 * seconds);
}

double MapGlobeExertion::level() const
{
    return std::clamp(std::max(0.8 * this->load, 0.35 * this->load + 0.65 * this->debt), 0.0, 1.0);
}

double MapGlobeExertion::breathsPerMinute() const
{
    return std::lerp(CalmPerMinute, HeaviestPerMinute, level());
}

double MapGlobeExertion::depth() const
{
    return std::lerp(0.25, 1.0, std::pow(level(), 0.7));
}

double MapGlobeExertion::breath() const
{
    // Calm: in, out and a pause. Heavy: in and out without one.
    const double in = std::lerp(0.36, 0.46, level()), out = std::lerp(0.42, 0.52, level());
    const double share = this->phase < in ? this->phase / in : this->phase < in + out ? 1.0 - (this->phase - in) / out : 0.0;
    return depth() * 0.5 * (1.0 - std::cos(std::numbers::pi * share));
}
