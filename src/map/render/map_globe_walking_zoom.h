#ifndef MAP_GLOBE_WALKING_ZOOM_H
#define MAP_GLOBE_WALKING_ZOOM_H

#include <algorithm>
#include <cmath>

// Binoculars of the player in walk mode: zoomed in while a button is held, the
// mouse wheel sets how much and is remembered for the next time. Belongs to the
// host's input state, so boarding and leaving vehicles do not touch it.
class MapGlobeWalkingZoom
{
public:
    static constexpr double DefaultFactor = 3.0;
    static constexpr double NearestFactor = 1.5;
    static constexpr double FarthestFactor = 12.0;

    void setHeld(bool held) { this->button_held = held; }
    bool held() const { return this->button_held; }
    void turn(double steps)
    {
        if (std::isfinite(steps))
            this->chosen_factor = std::clamp(this->chosen_factor * std::exp(0.15 * steps), NearestFactor, FarthestFactor);
    }
    double chosenFactor() const { return this->chosen_factor; }

    // Follows the button and the wheel smoothly. True while the picture changes.
    bool advance(double seconds)
    {
        if (!std::isfinite(seconds) || seconds <= 0.0)
            return false;
        const double part = 1.0 - std::exp(-14.0 * seconds);
        const bool share_changed = approach(this->shown_share, this->button_held ? 1.0 : 0.0, part);
        const bool zoom_changed = approach(this->shown_log, this->button_held ? std::log(this->chosen_factor) : 0.0, part);
        return share_changed || zoom_changed;
    }
    // At once, for leaving walk mode. The chosen factor stays.
    void reset()
    {
        this->button_held = false;
        this->shown_share = 0.0;
        this->shown_log = 0.0;
    }

    // 0 not zoomed to 1 zoomed in, however much.
    double share() const { return this->shown_share; }
    double factor() const { return std::exp(this->shown_log); }

private:
    static bool approach(double &value, double target, double part)
    {
        if (value == target)
            return false;
        value += (target - value) * part;
        if (std::abs(target - value) < 0.001)
            value = target;
        return true;
    }

    bool button_held = false;
    double chosen_factor = DefaultFactor;
    double shown_share = 0.0;
    double shown_log = 0.0;
};

#endif // MAP_GLOBE_WALKING_ZOOM_H
