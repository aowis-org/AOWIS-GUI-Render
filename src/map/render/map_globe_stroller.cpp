#include "map/render/map_globe_stroller.h"

#include <algorithm>
#include <cmath>
#include <functional>
#include <numbers>

namespace
{
using Point = MapGlobeStroller::Point;

double apart(const Point &a, const Point &b)
{
    return std::hypot(a.x - b.x, a.y - b.y);
}

const Point *nearest(const Point &self, const std::vector<Point> &others)
{
    const std::vector<Point>::const_iterator found = std::min_element(others.begin(), others.end(),
        [&self](const Point &a, const Point &b) { return apart(self, a) < apart(self, b); });
    return found == others.end() ? nullptr : &*found;
}
}

double MapGlobeStroller::between(double least, double most)
{
    return std::uniform_real_distribution<double>(least, most)(this->random);
}

void MapGlobeStroller::rest(double least_s, double most_s)
{
    this->walking = false;
    this->hindered_s = 0.0;
    this->around = 0.0;
    this->wait_s = between(least_s, most_s);
}

double MapGlobeStroller::room(const Senses &senses, double angle, double farthest_m)
{
    // Shoulder to shoulder with a little air between.
    constexpr double AsideM = 0.85;
    const double x = std::cos(angle), y = std::sin(angle);
    double result = farthest_m;
    const std::function<void(const Point &)> meet = [&](const Point &other)
    {
        const double ahead = (other.x - senses.self.x) * x + (other.y - senses.self.y) * y;
        const double aside = std::abs((other.x - senses.self.x) * y - (other.y - senses.self.y) * x);
        if (ahead > 0.0 && aside < AsideM)
            result = std::min(result, std::max(0.0, ahead - std::sqrt(AsideM * AsideM - aside * aside)));
    };
    for (const Point &other : senses.others)
        meet(other);
    meet(senses.player);
    return result;
}

bool MapGlobeStroller::chooseGoal(const Senses &senses)
{
    const Point &self = senses.self;
    // To somebody he does not stand with already, else somewhere.
    std::vector<Point> reachable;
    for (const Point &other : senses.others)
        if (apart(self, other) > TalkingM + 0.8 && apart(self, other) < CompanyM && apart(senses.home, other) < RadiusM)
            reachable.push_back(other);
    this->visiting = !reachable.empty() && between(0.0, 1.0) < 0.4;
    if (this->visiting)
    {
        const Point &other = reachable[std::min(reachable.size() - 1, std::size_t(between(0.0, double(reachable.size()))))];
        const double distance = apart(self, other);
        this->goal = {other.x + (self.x - other.x) * TalkingM / distance, other.y + (self.y - other.y) * TalkingM / distance, 0.0};
        return true;
    }
    // Where he can set out to without anybody right in front of him.
    for (int attempt = 0; attempt < 10; ++attempt)
    {
        const double direction = between(0.0, 2.0 * std::numbers::pi), radius = RadiusM * std::sqrt(between(0.0, 1.0));
        this->goal = {senses.home.x + radius * std::cos(direction), senses.home.y + radius * std::sin(direction), 0.0};
        if (apart(self, this->goal) > 2.0
            && room(senses, std::atan2(this->goal.y - self.y, this->goal.x - self.x), 2.5) >= 2.5)
            return true;
    }
    return false;
}

MapGlobeStroller::Decision MapGlobeStroller::advance(const Senses &senses, double seconds)
{
    constexpr double Pi = std::numbers::pi;
    Decision decision;
    if (!std::isfinite(seconds) || seconds <= 0.0)
        return decision;
    const Point &self = senses.self;
    if (!this->known)
    {
        this->known = true;
        this->last_self = self;
        rest(1.0, 5.0);
    }
    const double walked = apart(self, this->last_self) / seconds;
    this->last_self = self;
    const Point *const company = nearest(self, senses.others);

    if (!this->walking)
    {
        this->wait_s -= seconds;
        if (this->yielded_to)
            decision.look = this->yielded_to;
        else if (company && apart(self, *company) < TalkingM + 0.8)
            decision.look = *company;
        if (this->wait_s <= 0.0)
        {
            this->yielded_to.reset();
            this->walking = chooseGoal(senses);
            if (this->walking)
                this->angle = decision.look ? std::atan2(decision.look->y - self.y, decision.look->x - self.x) : this->angle;
            else
                rest(1.0, 3.0);
        }
    }

    double wanted_mps = 0.0;
    if (this->walking)
    {
        const double left = apart(self, this->goal);
        // Whoever he visits may have come closer.
        const bool met = this->visiting && company && apart(self, *company) < TalkingM + 0.1;
        const double straight = std::atan2(this->goal.y - self.y, this->goal.x - self.x);
        const double needed = std::min(left, 1.8);
        // The way that leaves the straight one least, first on the side begun.
        double way = straight, free = 0.0;
        for (int step = 0; step <= 8; ++step)
        {
            const double off = double((step + 1) / 2) * 0.32 * (step % 2 == 1 ? 1.0 : -1.0) * (this->around < 0.0 ? -1.0 : 1.0);
            const double there = room(senses, straight + off, needed);
            if (there > free + 0.05)
            {
                free = there;
                way = straight + off;
                if (there >= needed)
                    break;
            }
        }
        if (left < 0.35 || met)
            this->visiting ? rest(6.0, 16.0) : rest(3.0, 12.0);
        else if (free < 0.25)
        {
            // Nowhere to go: stop, look who it is, and go somewhere else later.
            const Point *const other = !company || apart(self, senses.player) < apart(self, *company) ? &senses.player : company;
            this->yielded_to = *other;
            decision.look = *other;
            rest(1.0, 4.0);
        }
        else
        {
            const double off_straight = std::remainder(way - straight, 2.0 * Pi);
            if (std::abs(off_straight) > 0.1)
                this->around = off_straight;
            // He goes where he looks: turns first and then sets out, in a bow.
            const double off = std::remainder(way - this->angle, 2.0 * Pi);
            constexpr double TurnRps = 1.9;
            this->angle += std::clamp(off, -TurnRps * seconds, TurnRps * seconds);
            decision.look = Point{self.x + 5.0 * std::cos(this->angle), self.y + 5.0 * std::sin(this->angle), 0.0};
            const double aligned = std::clamp((std::cos(off) - 0.5) / 0.4, 0.0, 1.0);
            wanted_mps = aligned * std::min({PaceMps, 0.4 + left, 0.35 + 0.8 * free});
        }
        this->hindered_s = this->speed_mps > 0.4 && walked < 0.4 * this->speed_mps ? this->hindered_s + seconds : 0.0;
        // Against a wall, or somebody pushes against him.
        if (this->hindered_s > 0.35)
        {
            rest(1.0, 3.0);
            wanted_mps = 0.0;
            this->speed_mps = 0.0;
        }
    }
    this->speed_mps += std::clamp(wanted_mps - this->speed_mps, -3.5 * seconds, 1.8 * seconds);
    double x = this->speed_mps * std::cos(this->angle), y = this->speed_mps * std::sin(this->angle);
    // Standing he steps out of the player's way.
    const double close = apart(self, senses.player);
    this->yielding_s = !this->walking && close < 0.80 ? this->yielding_s + seconds : close > 1.05 || this->walking ? 0.0 : this->yielding_s;
    if (this->yielding_s > 0.25 && close > 1.0e-6)
    {
        x += 0.8 * (self.x - senses.player.x) / close;
        y += 0.8 * (self.y - senses.player.y) / close;
    }
    decision.x_mps = x;
    decision.y_mps = y;
    return decision;
}
