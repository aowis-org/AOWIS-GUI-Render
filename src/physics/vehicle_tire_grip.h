#pragma once

#include <algorithm>
#include <cmath>

namespace aowis::physics {

// Provisional low-pressure tire parameters, not measurements of real tires.
// The tire coefficient is combined with the contacted surface below.
inline constexpr float VehicleTireGrip = 0.80f;
// Friction coefficient of static ground bodies (firm, dry soil or grass).
// With the tire coefficient this gives a usable grip of about 0.69 g.
inline constexpr float VehicleGroundFriction = 0.60f;
// Sideways grip relative to the rolling direction. The large lugs and soft
// casing slide sideways a little more easily, which skid steering relies on.
inline constexpr float VehicleSideGripRatio = 0.80f;
// Slip (relative to rolling speed) at which a tire delivers its full force.
// Below it the force builds up in proportion, like a pneumatic tire.
inline constexpr float VehiclePeakSlip = 0.12f;
// Sideways the tall, low-pressure casing deflects much further before it
// lets go (about 17 degrees of slip angle). Wide turns therefore cost little
// scrub, while tight ones saturate the grip.
inline constexpr float VehiclePeakSideSlip = 0.30f;

// Geometric-mean combination with the actual contacted surface. A
// zero-friction surface remains frictionless.
inline float vehicleCombinedGrip(float tireGrip, float surfaceGrip)
{
    if (!std::isfinite(tireGrip) || !std::isfinite(surfaceGrip))
        return 0.0f;
    return std::sqrt(std::max(0.0f, tireGrip) * std::max(0.0f, surfaceGrip));
}

struct TireImpulse {
    float longitudinal = 0.0f;
    float lateral = 0.0f;
};

// A tire has ONE grip budget, shared between driving/braking and cornering
// (friction ellipse). A spinning or locked wheel therefore loses side grip
// without any rule that looks at the chassis motion.
inline TireImpulse vehicleLimitTireImpulse(TireImpulse demand, float maxLongitudinal, float maxLateral)
{
    if (!(maxLongitudinal > 0.0f) || !(maxLateral > 0.0f) ||
        !std::isfinite(demand.longitudinal) || !std::isfinite(demand.lateral))
        return {};
    const float usage = std::hypot(demand.longitudinal / maxLongitudinal, demand.lateral / maxLateral);
    if (usage <= 1.0f)
        return demand;
    return {demand.longitudinal / usage, demand.lateral / usage};
}

}
