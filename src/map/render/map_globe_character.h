#ifndef MAP_GLOBE_CHARACTER_H
#define MAP_GLOBE_CHARACTER_H

#include "map/render/map_globe_posture.h"
#include "map/render/map_globe_vehicle_asset.h"

#include <algorithm>
#include <cmath>
#include <optional>
#include <vector>

// Turns the player's movement over the ground into a pose of the walking
// figure: which way it faces and how its clips "idle", "walk", "run" and "air"
// are blended. "crawl" (hands and knees) and "prone" (flat on the ground) are
// optional; without them the figure crouches. Independent of physics, input and the GPU.
class MapGlobeCharacterAnimator
{
public:
    // Ground covered by one loop (two steps) of the clips; the same as in the
    // GUI's tools/character-models/build_explorer.py, or the feet slide.
    static constexpr double WalkStrideM = 1.80;
    static constexpr double RunStrideM = 3.50;
    static constexpr double CrawlStrideM = 0.61;
    static constexpr double ProneStrideM = 1.22;

    // Strides of the figure's own clips where it names them. Survives reset().
    void useStridesOf(const MapGlobeVehicleAsset &asset);
    // Standing still, looking this way.
    void reset(double heading_deg);
    // Not in step with others who started at the same time.
    void startLater(double seconds) { this->clock_s = seconds; this->step_phase = seconds - std::floor(seconds); }
    // Horizontal distance actually covered since the last call.
    void advance(double seconds, double east_m, double north_m, bool airborne);

    double headingDeg() const { return this->heading_deg; }
    double speedMps() const;
    double eastMps() const { return this->east_mps; }
    double northMps() const { return this->north_mps; }
    // 0 upright, 1 crouched: the legs of the clips are bent, so every figure
    // with the joints of the shipped one can do it.
    void setCrouch(double share) { this->crouch_share = share; }
    double crouchShare() const { return this->crouch_share; }
    void setPosture(const MapGlobePosture &now) { this->current_posture = now; }
    const MapGlobePosture &posture() const { return this->current_posture; }
    // Held by somebody else: looks there at once.
    void hold(double heading_deg);
    // Turns on the spot while standing, once it is worth it.
    void face(double heading_deg, double seconds);
    // Somebody looks out of this figure, that way: the body stays under the head
    // and steps sideways and backwards instead of turning to where it goes.
    void setLook(std::optional<double> heading_deg) { this->look_deg = heading_deg; }
    // 1 standing, 0 crouched or on the ground.
    double uprightShare() const { return 1.0 - std::clamp(std::max(this->crouch_share, this->current_posture.low()), 0.0, 1.0); }
    static constexpr double LookTwistDeg = 55.0; // most between body and view
    // Position in the step, 0 to 1; the right heel lands at 0.
    double phase() const { return this->step_phase; }
    // Share of the running clip in the gait, and of the jump in the whole.
    double runShare() const;
    double airShare() const { return this->air_share; }

    // One matrix per slot of the skin, from the rest position to the current
    // one in the model's (GLB) axes. Empty if a clip or the skeleton is missing.
    std::vector<QMatrix4x4> skinMatrices(const MapGlobeVehicleAsset &asset) const;

private:
    double walk_stride_m = WalkStrideM;
    double run_stride_m = RunStrideM;
    double crawl_stride_m = CrawlStrideM;
    double prone_stride_m = ProneStrideM;
    // Speeds up and slows down, as whoever turns has to.
    void turn(double wanted_deg, double most_dps, double dps2, double seconds);
    // Turning on the spot takes small steps.
    double steppingMps() const;
    double heading_deg = 0.0;
    double turn_dps = 0.0;
    bool turned = false; // since the last advance()
    bool facing = false;
    std::optional<double> look_deg;
    bool backwards = false;
    double east_mps = 0.0;
    double north_mps = 0.0;
    double step_phase = 0.0;
    double clock_s = 0.0;
    double air_seconds = 0.0;
    double air_share = 0.0;
    double crouch_share = 0.0;
    MapGlobePosture current_posture;
};

#endif // MAP_GLOBE_CHARACTER_H
