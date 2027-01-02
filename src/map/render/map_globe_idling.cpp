#include "map/render/map_globe_idling.h"

#include <algorithm>
#include <cmath>
#include <functional>
#include <utility>

namespace
{
constexpr double BeginS = 1.2, StopS = 0.35;
constexpr double GoOverS = 2.0;             // from one resting pose to another
constexpr double GestureInS = 0.7, GestureOutS = 0.8;
constexpr double LongestWaitS = 3.0;        // until he is free for what somebody chose

double eased(double share)
{
    const double s = std::clamp(share, 0.0, 1.0);
    return s * s * (3.0 - 2.0 * s);
}
}

void MapGlobeIdling::use(const MapGlobeFigureConfig &wanted, std::vector<double> lengths)
{
    this->config = wanted;
    this->durations = std::move(lengths);
    const std::function<bool(const MapGlobeFigureConfig::Choice &)> unusable = [this](const MapGlobeFigureConfig::Choice &one)
    {
        return one.clip < 0 || std::size_t(one.clip) >= this->durations.size() || !(duration(one.clip) > 0.0);
    };
    std::erase_if(this->config.rests, unusable);
    std::erase_if(this->config.gestures, unusable);
    begin(1);
}

void MapGlobeIdling::begin(unsigned seed)
{
    this->random.seed(seed);
    this->random.discard(3);
    this->at_it = 0.0;
    this->resting = this->before = this->made = {};
    this->asked = this->asked_before = {};
    this->asked_ending = false;
    this->made_last = -1;
    this->ending = false;
    this->rest_left_s = 0.0;
    this->gesture_left_s = within(this->config.gesture_every_s) * 0.5;
}

double MapGlobeIdling::within(const MapGlobeFigureConfig::Range &range)
{
    return std::uniform_real_distribution<double>(range.least, std::nextafter(range.most, range.most + 1.0))(this->random);
}

int MapGlobeIdling::chosen(const std::vector<MapGlobeFigureConfig::Choice> &choices, int not_again)
{
    double sum = 0.0;
    for (const MapGlobeFigureConfig::Choice &one : choices)
        sum += one.clip != not_again ? one.weight : 0.0;
    if (!(sum > 0.0))
        return not_again;
    double left = std::uniform_real_distribution<double>(0.0, sum)(this->random);
    int last = not_again;
    for (const MapGlobeFigureConfig::Choice &one : choices)
        if (one.clip != not_again)
        {
            last = one.clip;
            left -= one.weight;
            if (left < 0.0)
                break;
        }
    return last;
}

void MapGlobeIdling::play(int clip, bool repeats)
{
    if (clip < 0 || std::size_t(clip) >= this->durations.size() || !(duration(clip) > 0.0))
        return;
    if (this->asked.share > 0.0)
        this->asked_before = this->asked;
    this->asked = {clip, 0.0, 0.0};
    this->asked_repeats = repeats;
    this->asked_begun = this->asked_ending = false;
    this->asked_waiting_s = 0.0;
}

void MapGlobeIdling::stop()
{
    this->asked_ending = this->asked.clip >= 0;
}

void MapGlobeIdling::advanceAsked(double seconds, bool free)
{
    if (this->asked.clip < 0)
        return;
    if (!free && !this->asked_begun && !this->asked_ending)
    {
        this->asked_waiting_s += seconds;
        if (this->asked_waiting_s > LongestWaitS)
            stop();
        return;
    }
    this->asked_begun = true;
    const double length = duration(this->asked.clip), out = std::min(GestureOutS, 0.4 * length);
    this->asked.seconds += seconds;
    if (this->asked_repeats)
        this->asked.seconds = std::fmod(this->asked.seconds, length);
    this->asked_ending = this->asked_ending || !free || (!this->asked_repeats && this->asked.seconds >= length - out);
    if (this->asked_before.clip >= 0)
        this->asked_before.seconds = std::fmod(this->asked_before.seconds + seconds, duration(this->asked_before.clip));
    if (this->asked_ending)
    {
        this->asked.share = std::max(0.0, this->asked.share - seconds / out);
        this->asked_before.share = std::max(0.0, this->asked_before.share - seconds / out);
        if (this->asked.share <= 0.0 && this->asked_before.share <= 0.0)
        {
            this->asked = this->asked_before = {};
            this->asked_ending = false;
        }
        return;
    }
    this->asked.share = std::min(1.0, this->asked.share + seconds / GestureInS);
    if (this->asked.share >= 1.0)
        this->asked_before = {};
}

void MapGlobeIdling::advance(double seconds, bool free)
{
    if ((!this->config.idles() && !playing() && this->at_it <= 0.0) || !std::isfinite(seconds) || seconds <= 0.0)
        return;
    advanceAsked(seconds, free);
    this->at_it = free ? std::min(1.0, this->at_it + seconds / BeginS) : std::max(0.0, this->at_it - seconds / StopS);
    for (Playing *const one : {&this->resting, &this->before})
        if (one->clip >= 0)
            one->seconds = std::fmod(one->seconds + seconds, duration(one->clip));
    if (!free)
    {
        // The next time he begins anew, and not with a gesture.
        if (this->at_it <= 0.0)
        {
            this->resting = this->before = this->made = {};
            this->ending = false;
            this->rest_left_s = 0.0;
            if (this->asked_begun)
            {
                this->asked = this->asked_before = {};
                this->asked_ending = false;
            }
        }
        this->gesture_left_s = std::max(this->gesture_left_s, 0.25 * this->config.gesture_every_s.least);
        return;
    }
    if (this->resting.clip < 0 && !this->config.rests.empty())
    {
        this->resting.clip = chosen(this->config.rests, -1);
        this->resting.seconds = within({0.0, duration(this->resting.clip)});
        this->resting.share = 1.0;
        this->rest_left_s = within(this->config.rest_s);
    }
    this->resting.share = std::min(1.0, this->resting.share + seconds / GoOverS);
    if (this->resting.share >= 1.0)
        this->before = {};
    if (this->made.clip >= 0)
    {
        this->made.seconds += seconds;
        const double out = std::min(GestureOutS, 0.4 * duration(this->made.clip));
        this->ending = this->ending || this->made.seconds >= duration(this->made.clip) - out;
        this->made.share = std::clamp(this->made.share + (this->ending ? -seconds / out : seconds / GestureInS), 0.0, 1.0);
        if (this->ending && this->made.share <= 0.0)
        {
            this->made = {};
            this->ending = false;
            this->gesture_left_s = within(this->config.gesture_every_s);
        }
        return;
    }
    this->rest_left_s -= seconds;
    this->gesture_left_s -= seconds;
    if (this->before.clip >= 0 || playing())
        return;
    if (this->gesture_left_s <= 0.0 && !this->config.gestures.empty())
    {
        this->made = {chosen(this->config.gestures, this->made_last), 0.0, 0.0};
        this->made_last = this->made.clip;
    }
    else if (this->rest_left_s <= 0.0 && this->resting.clip >= 0)
    {
        const int next = chosen(this->config.rests, this->resting.clip);
        this->rest_left_s = within(this->config.rest_s);
        if (next != this->resting.clip)
        {
            this->before = this->resting;
            this->resting = {next, within({0.0, duration(next)}), 0.0};
        }
    }
}

std::array<MapGlobeIdling::Layer, 5> MapGlobeIdling::layers() const
{
    const double all = eased(this->at_it);
    std::array<Layer, 5> result;
    if (this->before.clip >= 0)
        result[0] = {this->before.clip, this->before.seconds, all};
    if (this->resting.clip >= 0)
        result[1] = {this->resting.clip, this->resting.seconds, all * eased(this->resting.share)};
    if (this->made.clip >= 0)
        result[2] = {this->made.clip, std::min(this->made.seconds, duration(this->made.clip)), all * eased(this->made.share)};
    if (this->asked_before.clip >= 0)
        result[3] = {this->asked_before.clip, this->asked_before.seconds, all * eased(this->asked_before.share)};
    if (this->asked.clip >= 0)
        result[4] = {this->asked.clip, std::min(this->asked.seconds, duration(this->asked.clip)), all * eased(this->asked.share)};
    return result;
}
