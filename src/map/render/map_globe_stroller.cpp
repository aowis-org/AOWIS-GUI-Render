#include "map/render/map_globe_stroller.h"

#include <algorithm>
#include <cmath>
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
    this->wait_s = between(least_s, most_s);
}

MapGlobeStroller::Decision MapGlobeStroller::advance(const Senses &senses, double seconds)
{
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
        if (company && apart(self, *company) < TalkingM + 0.8)
            decision.look = *company;
        if (this->wait_s <= 0.0)
        {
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
            }
            else
            {
                const double angle = between(0.0, 2.0 * std::numbers::pi), radius = RadiusM * std::sqrt(between(0.0, 1.0));
                this->goal = {senses.home.x + radius * std::cos(angle), senses.home.y + radius * std::sin(angle), 0.0};
            }
            this->walking = apart(self, this->goal) > 1.5;
            if (!this->walking)
                rest(1.0, 3.0);
        }
    }

    double want_x = 0.0, want_y = 0.0;
    if (this->walking)
    {
        const double left = apart(self, this->goal);
        // Whoever he visits may have come closer.
        const bool met = this->visiting && company && apart(self, *company) < TalkingM;
        this->hindered_s = walked < 0.3 * std::hypot(this->x_mps, this->y_mps) ? this->hindered_s + seconds
                                                                              : std::max(0.0, this->hindered_s - seconds);
        if (left < 0.35 || met)
            this->visiting ? rest(6.0, 16.0) : rest(3.0, 12.0);
        else if (this->hindered_s > 1.2)
            rest(1.0, 3.0);
        else
        {
            const double pace = std::min(PaceMps, 0.4 + left);
            want_x = pace * (this->goal.x - self.x) / left;
            want_y = pace * (this->goal.y - self.y) / left;
        }
    }
    // Around others in the way and out of theirs: sideways rather than back.
    std::vector<Point> near = senses.others;
    near.push_back(senses.player);
    for (const Point &other : near)
    {
        const double away_x = self.x - other.x, away_y = self.y - other.y, distance = std::hypot(away_x, away_y);
        const double personal = this->walking ? 1.1 : 0.65;
        if (distance >= personal || distance < 1.0e-6)
            continue;
        const double push = 1.6 * (personal - distance) / personal / distance;
        const double side = want_x * away_y - want_y * away_x >= 0.0 ? 1.0 : -1.0;
        want_x += push * (away_x - (this->walking ? side * away_y : 0.0));
        want_y += push * (away_y + (this->walking ? side * away_x : 0.0));
    }
    const double most = std::hypot(want_x, want_y);
    if (most > PaceMps)
    {
        want_x *= PaceMps / most;
        want_y *= PaceMps / most;
    }
    // Never on towards somebody who is right there.
    for (const Point &other : near)
    {
        const double to_x = other.x - self.x, to_y = other.y - self.y, distance = std::hypot(to_x, to_y);
        const double towards = distance > 1.0e-6 ? (want_x * to_x + want_y * to_y) / distance : 0.0;
        if (distance < 0.85 && towards > 0.0)
        {
            want_x -= towards * to_x / distance;
            want_y -= towards * to_y / distance;
        }
    }
    const double change = std::hypot(want_x - this->x_mps, want_y - this->y_mps);
    const double share = change > 1.0e-9 ? std::min(1.0, 7.0 * seconds / change) : 1.0;
    this->x_mps += (want_x - this->x_mps) * share;
    this->y_mps += (want_y - this->y_mps) * share;
    decision.x_mps = this->x_mps;
    decision.y_mps = this->y_mps;
    return decision;
}
