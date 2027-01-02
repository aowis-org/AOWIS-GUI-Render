#ifndef MAP_GLOBE_CHARACTER_H
#define MAP_GLOBE_CHARACTER_H

#include "map/render/map_globe_exertion.h"
#include "map/render/map_globe_idling.h"
#include "map/render/map_globe_posture.h"
#include "map/render/map_globe_vehicle_asset.h"

#include <algorithm>
#include <cmath>
#include <optional>
#include <vector>

// Turns the player's movement over the ground into a pose of the walking
// figure: which way it faces and how its clips "idle", "walk", "run" and "air"
// are blended. "jump" (on the spot), "leap" (out of a run, off the left foot)
// and "leap_mirrored" are optional; without "jump" the figure jumps as it falls,
// in "air". "crawl" (hands and knees) and "prone" (flat on the ground) are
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

    // Strides of the figure's own clips where it names them, whether it has clips
    // for jumping, and what its config has it do while it stands still. Survives reset().
    void useStridesOf(const MapGlobeVehicleAsset &asset);
    // Standing still, looking this way.
    void reset(double heading_deg);
    // Somebody the player steers: waits before he does anything by himself. Survives reset().
    void idleAsPlayer(bool player) { this->steered = player; }
    // What he does then, and when; the same seed, the same things.
    void beginIdling(unsigned seed) { this->idling.begin(seed); }
    // One of the figure's clips, chosen by somebody, while he stands still.
    void playAnimation(int clip, bool repeats) { this->idling.play(clip, repeats); }
    void stopAnimation() { this->idling.stop(); }
    const MapGlobeIdling &idlesBy() const { return this->idling; }
    // Not in step with others who started at the same time.
    void startLater(double seconds) { this->clock_s = seconds; this->step_phase = seconds - std::floor(seconds); }
    // Horizontal distance actually covered since the last call, and how fast he rises.
    void advance(double seconds, double east_m, double north_m, bool airborne, double up_mps = 0.0);
    // Bends the knees for a jump on the spot: 0 not at all, 1 about to take off.
    void prepareJump(double share) { this->jump_preparation = std::clamp(share, 0.0, 1.0); }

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
    // Out of breath he stands bent over, hands on his knees, then on his hips.
    void setExertion(const MapGlobeExertion &now) { this->exertion = now; }
    bool leansOnKnees() const { return !this->look_deg && this->exertion.onKnees() > 0.03; }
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
    // Share of the running clip in the gait, of falling and of the jump in the whole.
    double runShare() const;
    double airShare() const { return this->air_share; }
    double jumpShare() const { return this->jump.share; }
    // -1 to 0 before he takes off, 0 to 1 in the air, 1 to 2 landing.
    double jumpProgress() const { return this->jump.progress; }

    // One matrix per slot of the skin, from the rest position to the current
    // one in the model's (GLB) axes. Empty if a clip or the skeleton is missing.
    std::vector<QMatrix4x4> skinMatrices(const MapGlobeVehicleAsset &asset) const;

private:
    struct Jump
    {
        enum class Stage { None, Preparing, Flying, Landing, Ending };
        Stage stage = Stage::None;
        double progress = 0.0;
        double behind = 0.0; // of the progress against where it should be, soon made up for
        double landed = 0.0;
        double seconds = 0.0; // since it began
        double waiting = 0.0; // ready, until the feet leave the ground
        double leap = 0.0; // share of the jump out of a run
        bool mirrored = false;
        double share = 0.0;
    };
    void advanceJump(double seconds, bool airborne, double up_mps);
    void beginJump(Jump::Stage stage, double progress);
    MapGlobeIdling idling;
    bool steered = false;
    double player_idles_after_s = 0.0; // 0 never
    double still_s = 0.0;
    bool held = false; // since the last advance()
    bool jumps = false;
    Jump jump;
    Jump jump_before; // seen until the next one has begun
    double jump_preparation = 0.0;
    double rise_mps = 0.0;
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
    MapGlobeExertion exertion;
};

#endif // MAP_GLOBE_CHARACTER_H
