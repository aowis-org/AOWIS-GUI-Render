#include "map/render/map_globe_companion.h"

namespace
{
double apart(const MapGlobeCompanion::Point &a, const MapGlobeCompanion::Point &b)
{
    return std::hypot(a.x - b.x, a.y - b.y);
}
constexpr double TrackStepM = 0.6;
constexpr std::size_t LongestTrack = 200;
constexpr double ReactionS = 0.3;
constexpr double AccelerationMps2 = 14.0;
}

void MapGlobeCompanion::reset()
{
    *this = {};
}

MapGlobeCompanion::Decision MapGlobeCompanion::advance(const Senses &senses, double seconds)
{
    Decision decision;
    decision.crouch = this->crouched;
    if (!std::isfinite(seconds) || seconds <= 0.0)
        return decision;
    const Point &player = senses.player;
    const Point &self = senses.self;
    if (!this->known)
    {
        this->known = true;
        this->last_player = player;
        this->last_self = self;
        this->crouched = senses.player_crouched;
    }
    const double settle = 1.0 - std::exp(-seconds / 0.15);
    this->player_x_mps += ((player.x - this->last_player.x) / seconds - this->player_x_mps) * settle;
    this->player_y_mps += ((player.y - this->last_player.y) / seconds - this->player_y_mps) * settle;
    const double walked = apart(self, this->last_self) / seconds;
    this->last_player = player;
    this->last_self = self;
    const double distance = apart(player, self);
    decision.lost = distance > LostM || std::abs(player.height - self.height) > LostM;

    // Notices a moment later, as people do.
    this->crouch_delay_s = senses.player_crouched == this->crouched ? 0.0 : this->crouch_delay_s + seconds;
    if (this->crouch_delay_s > ReactionS)
    {
        this->crouched = senses.player_crouched;
        this->crouch_delay_s = 0.0;
    }
    decision.crouch = this->crouched;

    if (this->track.empty() || apart(this->track.back(), player) >= TrackStepM)
        this->track.push_back(player);
    if (this->track.size() > LongestTrack)
        this->track.pop_front();
    // Drop what is reached or passed.
    while (this->track.size() > 1
           && (apart(self, this->track.front()) < 1.2 || apart(self, this->track[1]) <= apart(self, this->track.front())))
        this->track.pop_front();

    this->following = this->following ? distance > RestM : distance > FollowM;
    this->aside = !this->following && (this->aside ? distance < PersonalM + 0.5 : distance < PersonalM);
    const double player_mps = std::hypot(this->player_x_mps, this->player_y_mps);
    double x = 0.0, y = 0.0, wanted = 0.0;
    if (this->following)
    {
        // Straight to him at the end of the track.
        const Point &goal = this->track.size() > 2 ? this->track.front() : player;
        x = goal.x - self.x;
        y = goal.y - self.y;
        wanted = std::clamp(player_mps + 1.3 * (distance - RestM - 0.4), 0.9,
                            this->crouched ? FastestCrouchedMps : FastestMps);
    }
    else if (this->aside)
    {
        // Out of his way: across where he walks to, else straight away.
        x = self.x - player.x;
        y = self.y - player.y;
        if (std::hypot(x, y) < 0.05)
            x = 1.0;
        if (player_mps > 0.4)
        {
            const double side = this->player_x_mps * y - this->player_y_mps * x >= 0.0 ? 1.0 : -1.0;
            x = -side * this->player_y_mps;
            y = side * this->player_x_mps;
        }
        wanted = this->crouched ? 1.0 : 1.8;
    }
    const double length = std::hypot(x, y);
    const double want_x = length > 1.0e-6 ? wanted * x / length : 0.0;
    const double want_y = length > 1.0e-6 ? wanted * y / length : 0.0;
    const double change = std::hypot(want_x - this->x_mps, want_y - this->y_mps);
    const double share = change > 1.0e-9 ? std::min(1.0, AccelerationMps2 * seconds / change) : 1.0;
    this->x_mps += (want_x - this->x_mps) * share;
    this->y_mps += (want_y - this->y_mps) * share;
    decision.x_mps = this->x_mps;
    decision.y_mps = this->y_mps;

    // Something is in the way: jump, and in the end give up.
    const bool hindered = this->following && walked < 0.3 * std::hypot(this->x_mps, this->y_mps);
    this->hindered_s = hindered ? this->hindered_s + seconds : std::max(0.0, this->hindered_s - 2.0 * seconds);
    this->until_jump_s = std::max(0.0, this->until_jump_s - seconds);
    if (this->hindered_s > 0.5 && this->until_jump_s <= 0.0 && !senses.self_airborne && !this->crouched)
    {
        decision.jump = true;
        this->until_jump_s = 1.2;
    }
    decision.lost = decision.lost || this->hindered_s > 4.0;
    return decision;
}
