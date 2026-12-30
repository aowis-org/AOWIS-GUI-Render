#include "map/render/map_globe_companion.h"

#include <array>
#include <cstdio>
#include <functional>

namespace
{
int failures = 0;
void check(bool ok, const char *what, double value = 0.0)
{
    if (ok)
        return;
    std::fprintf(stderr, "FAIL: %s (%.3f)\n", what, value);
    ++failures;
}

struct Scene
{
    MapGlobeCompanion mind;
    MapGlobeCompanion::Point player, self{-2.5, 0.0, 0.0};
    MapGlobeCompanion::Decision last;
    bool crouched = false;
    MapGlobeStance stance = MapGlobeStance::Upright;
    int jumps = 0;
    // A wall may stop the companion.
    std::function<bool(double, double)> blocked = [](double, double) { return false; };
    double apart() const { return std::hypot(this->player.x - this->self.x, this->player.y - this->self.y); }
    void run(double seconds, double x_mps, double y_mps)
    {
        constexpr double step = 1.0 / 60.0;
        for (int i = 0; i < int(std::lround(seconds / step)); ++i)
        {
            this->player.x += x_mps * step;
            this->player.y += y_mps * step;
            this->last = this->mind.advance({this->player, this->self, this->crouched, false, 0, {}, this->stance}, step);
            this->jumps += this->last.jump ? 1 : 0;
            const double x = this->self.x + this->last.x_mps * step, y = this->self.y + this->last.y_mps * step;
            if (this->blocked(x, y))
                continue;
            this->self.x = x;
            this->self.y = y;
        }
    }
};
}

int main()
{
    using namespace MapGlobeWalkingMotion;
    {
        Scene s;
        s.run(2.0, 0.0, 0.0);
        check(s.self.x == -2.5 && !s.last.lost, "stands while the player stands near");
        s.run(10.0, WalkSpeedMps, 0.0);
        check(s.apart() > 1.2 && s.apart() < 4.0, "keeps up walking", s.apart());
        s.run(10.0, 0.0, RunSpeedMps);
        check(s.apart() > 1.2 && s.apart() < 6.5, "keeps up running", s.apart());
        s.run(4.0, 0.0, 0.0);
        check(s.apart() > 1.4 && s.apart() < 2.4, "stops close by", s.apart());
        check(std::hypot(s.last.x_mps, s.last.y_mps) < 0.01 && s.jumps == 0, "comes to rest");
    }
    {
        Scene s;
        s.crouched = true;
        s.run(0.2, 0.0, 0.0);
        s.crouched = false;
        s.run(0.1, 0.0, 0.0);
        s.crouched = true;
        s.run(0.15, 0.0, 0.0);
        s.run(0.5, 0.0, 0.0);
        check(s.last.crouch, "crouches with the player");
        s.run(8.0, CrouchSpeedMps, 0.0);
        check(s.last.crouch && s.apart() < 4.0, "keeps up crouching", s.apart());
        check(std::hypot(s.last.x_mps, s.last.y_mps) <= MapGlobeCompanion::FastestCrouchedMps + 1e-9, "no running while crouching");
        s.crouched = false;
        s.run(0.2, 0.0, 0.0);
        check(s.last.crouch, "a moment later, not at the same time");
        s.run(0.3, 0.0, 0.0);
        check(!s.last.crouch, "stands up with the player");
        s.stance = MapGlobeStance::Prone;
        s.run(1.0, 0.0, 0.0);
        check(s.last.stance == MapGlobeStance::Prone, "lies down with the player");
        s.run(12.0, ProneSpeedMps, 0.0);
        check(s.apart() < 5.0 && std::hypot(s.last.x_mps, s.last.y_mps) <= MapGlobeCompanion::FastestProneMps + 1e-9, "crawls along", s.apart());
        s.stance = MapGlobeStance::Upright;
        s.run(1.0, 0.0, 0.0);
        check(s.last.stance == MapGlobeStance::Upright, "gets up again");
    }
    {
        // Round a wall along the player's track instead of straight into it.
        Scene s;
        s.blocked = [](double x, double y) { return x > 4.0 && x < 5.0 && y < 6.0; };
        s.run(2.0, 0.0, 4.0);
        s.run(3.0, 4.0, 0.0);
        s.run(2.0, 0.0, -4.0);
        s.run(5.0, 0.0, 0.0);
        check(s.apart() < 2.6, "follows around obstacles", s.apart());
    }
    {
        Scene s;
        s.blocked = [](double x, double) { return x > 0.0; };
        s.run(3.0, 3.0, 0.0);
        check(s.jumps > 0 && !s.last.lost, "jumps where he is stuck");
        s.run(5.0, 3.0, 0.0);
        check(s.last.lost, "gives up in the end");
    }
    {
        // Two on the same spot part and stop.
        std::array<MapGlobeCompanion, 2> minds;
        std::array<MapGlobeCompanion::Point, 2> places{{{1.5, 0.0, 0.0}, {1.5, 0.0, 0.0}}};
        double speed = 0.0;
        for (int i = 0; i < 300; ++i)
        {
            std::array<MapGlobeCompanion::Decision, 2> decisions;
            for (std::size_t k = 0; k < 2; ++k)
                decisions[k] = minds[k].advance({{}, places[k], false, false, int(k), {places[1 - k]}}, 1.0 / 60);
            for (std::size_t k = 0; k < 2; ++k)
            {
                places[k].x += decisions[k].x_mps / 60;
                places[k].y += decisions[k].y_mps / 60;
            }
            speed = std::hypot(decisions[0].x_mps, decisions[0].y_mps) + std::hypot(decisions[1].x_mps, decisions[1].y_mps);
        }
        const double gap = std::hypot(places[0].x - places[1].x, places[0].y - places[1].y);
        check(gap > 0.75 && gap < 2.5, "companions keep apart", gap);
        check(speed < 0.05, "and then stand still", speed);
    }
    {
        Scene s;
        s.self = {0.5, 0.1, 0.0};
        s.run(2.0, 0.0, 0.0);
        check(s.apart() > MapGlobeCompanion::PersonalM && s.apart() < 2.0, "steps aside", s.apart());
        s.player = {500.0, 0.0, 0.0};
        s.run(0.05, 0.0, 0.0);
        check(s.last.lost, "lost when far away");
    }
    if (failures == 0)
        std::puts("Companion: ok");
    return failures == 0 ? 0 : 1;
}
