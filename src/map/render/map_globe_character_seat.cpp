#include "map/render/map_globe_character_seat.h"
#include "map/render/map_globe_character_limbs.h"

#include <algorithm>
#include <cmath>
#include <functional>
#include <numbers>
#include <optional>

namespace
{
using namespace MapGlobeCharacterLimbs;
constexpr float Degrees = float(std::numbers::pi / 180.0);

// Hands at a quarter to three on a steering wheel, thumbs up.
void holdWheel(MapGlobeSeat &seat, const QVector3D &centre, float radius, const QVector3D &to_driver)
{
    const QVector3D facing = to_driver.normalized();
    const QVector3D up = QVector3D(0.0f, -facing.z(), facing.y());
    for (std::size_t side = 0; side < 2; ++side)
    {
        const float s = side == 0 ? -1.0f : 1.0f;
        const float angle = 12.0f * Degrees;
        MapGlobeSeat::Hand &hand = seat.hands[side];
        hand.grip = centre + radius * (QVector3D(s * std::cos(angle), 0, 0) + up * std::sin(angle));
        hand.thumb = (up * std::cos(angle) - QVector3D(s * std::sin(angle), 0, 0)).normalized();
        hand.reach = -facing;
        hand.elbow = QVector3D(s * 0.75f, -0.65f, -0.1f);
    }
}
}

// The numbers follow the models' own layouts in the GUI's tools/vehicle-models.
MapGlobeSeat mapGlobeSeat(MapGlobeVehicleKind kind)
{
    MapGlobeSeat seat;
    switch (kind)
    {
    case MapGlobeVehicleKind::Motorbike:
        seat.hip = {0.0f, 0.965f, -0.400f};
        seat.lean_deg = 14.0f;
        seat.most_wind_mps = 8.0f;
        for (std::size_t side = 0; side < 2; ++side)
        {
            const float s = side == 0 ? -1.0f : 1.0f;
            MapGlobeSeat::Hand &hand = seat.hands[side];
            hand.grip = {s * 0.408f, 1.199f, 0.267f};
            hand.thumb = QVector3D(-s * 0.062f, 0.004f, 0.020f).normalized();
            hand.reach = {s * 0.12f, -0.30f, 0.95f};
            hand.elbow = {s * 0.80f, -0.45f, -0.40f};
            seat.feet[side] = {{s * 0.240f, 0.372f, -0.115f}, -4.0f, {s * 0.30f, 0.45f, 0.85f}};
        }
        break;
    case MapGlobeVehicleKind::Buggy:
        seat.hip = {-0.34f, 0.815f, -0.120f};
        seat.lean_deg = -15.0f;
        seat.most_lean_deg = -24.0f;
        seat.headroom_y = 1.765f;
        holdWheel(seat, {-0.34f, 1.105f, 0.235f}, 0.162f, {0.0f, 0.41f, -0.91f});
        seat.feet[0] = {{-0.450f, 0.585f, 0.315f}, 38.0f, {-0.30f, 0.80f, 0.45f}};
        seat.feet[1] = {{-0.270f, 0.585f, 0.315f}, 38.0f, {0.18f, 0.80f, 0.45f}};
        break;
    case MapGlobeVehicleKind::DesertBuggy:
        seat.hip = {-0.31f, 0.560f, -0.310f};
        seat.lean_deg = -19.0f;
        seat.most_lean_deg = -22.0f;
        seat.headroom_y = 1.415f;
        holdWheel(seat, {-0.31f, 0.981f, -0.021f}, 0.165f, {0.0f, 0.44f, -0.90f});
        seat.feet[0] = {{-0.395f, 0.470f, 0.545f}, 45.0f, {-0.25f, 0.85f, 0.40f}};
        seat.feet[1] = {{-0.225f, 0.470f, 0.545f}, 45.0f, {0.25f, 0.85f, 0.40f}};
        break;
    case MapGlobeVehicleKind::Sherp:
        seat.hip = {-0.36f, 1.310f, 0.885f};
        seat.lean_deg = -4.0f;
        seat.most_lean_deg = -17.0f;
        seat.headroom_y = 2.165f;
        seat.most_wind_mps = 0.6f;
        // Left hand on the two steering levers, the other on the gear lever.
        seat.hands[0] = {{-0.565f, 1.560f, 1.040f}, {1.0f, 0.0f, 0.0f}, {0.0f, -0.25f, 0.97f}, 1.0f, {-0.10f, -0.80f, -0.60f}};
        seat.hands[1] = {{-0.150f, 1.468f, 1.024f}, {-0.95f, 0.05f, 0.30f}, {0.25f, -0.35f, 0.90f}, 0.6f, {0.60f, -0.70f, -0.35f}};
        seat.feet[0] = {{-0.460f, 1.105f, 1.215f}, 28.0f, {-0.12f, 0.80f, 0.55f}};
        seat.feet[1] = {{-0.270f, 1.105f, 1.215f}, 28.0f, {0.10f, 0.80f, 0.55f}};
        break;
    }
    return seat;
}

bool mapGlobeSitsAstride(MapGlobeVehicleKind kind)
{
    return kind == MapGlobeVehicleKind::Motorbike;
}

std::vector<MapGlobeSeatSupport> mapGlobeSeatSupports(const MapGlobeSeat &seat, MapGlobeVehicleKind kind)
{
    // From the lower to the upper corner, seen from the hips.
    std::vector<MapGlobeSeatSupport> result;
    if (mapGlobeSitsAstride(kind) && seat.hip.z() < -0.55f)
    {
        // Behind the driver, in the model's own axes.
        const std::function<void(const QVector3D &, const QVector3D &)> part = [&result](const QVector3D &from, const QVector3D &to)
        {
            result.push_back({0.5f * (from + to), 0.5f * (to - from)});
        };
        part({-0.125f, 0.35f, -0.90f}, {0.125f, seat.hip.y() - 0.105f, -0.50f});     // cushion and frame
        part({-0.115f, 0.35f, -0.60f}, {0.115f, 0.85f, 0.20f});                      // the driver's saddle
        part({-0.17f, 0.85f, -0.50f}, {0.17f, 1.45f, 0.0f});                         // and himself
        part({-0.28f, 0.98f, -1.10f}, {0.28f, 1.21f, -0.85f});                       // luggage on the rack
        for (const float side : {-1.0f, 1.0f})
            part({side < 0.0f ? -0.49f : 0.26f, 0.50f, -0.95f}, {side < 0.0f ? -0.26f : 0.49f, 0.865f, -0.50f}); // cases
        return result;
    }
    const std::function<void(const QVector3D &, const QVector3D &)> box = [&](const QVector3D &from, const QVector3D &to)
    {
        result.push_back({seat.hip + 0.5f * (from + to), 0.5f * (to - from)});
    };
    const float down = -seat.hip.y();
    if (mapGlobeSitsAstride(kind))
    {
        box({-0.115f, down + 0.35f, -0.35f}, {0.115f, -0.115f, 0.25f});  // saddle and frame
        box({-0.125f, down + 0.35f, 0.25f}, {0.125f, 0.03f, 0.62f});     // tank and engine
        box({-0.100f, down, -1.10f}, {0.100f, -0.10f, -0.35f});          // rear wheel
        return result;
    }
    const float floor = std::min(seat.feet[0].ball.y(), seat.feet[1].ball.y()) - 0.04f - seat.hip.y();
    // Deep and wide, so that nothing comes out on the wrong side.
    constexpr float Deep = 1.5f;
    box({-0.27f - Deep, -Deep, -0.30f - Deep}, {0.27f + Deep, -0.105f, 0.24f});
    box({-0.27f - Deep, floor - Deep, 0.24f}, {0.27f + Deep, floor, 0.24f + Deep});
    for (const float side : {-1.0f, 1.0f})
        box({side < 0.0f ? -0.27f - Deep : 0.27f, floor - Deep, -0.30f}, {side < 0.0f ? -0.27f : 0.27f + Deep, 0.30f, 0.24f + Deep});
    box({-0.27f, -0.105f, -0.22f - Deep}, {0.27f, 0.30f, -0.22f}); // backrest
    return result;
}

namespace
{
// Somebody on a low bench along the side of the SHERP, knees up and hands on them.
MapGlobeSeat benchSeat(float side, float along, float facing_deg)
{
    MapGlobeSeat seat;
    seat.hip = {side * 0.470f, 1.450f, along};
    seat.facing_deg = -side * facing_deg;
    seat.lean_deg = 4.0f;
    seat.most_lean_deg = -0.5f; // the wall is right behind him
    seat.headroom_y = along < -1.0f ? 2.350f : 2.385f;
    seat.most_wind_mps = 0.6f;
    // Short of the feet opposite; those who turn back put one foot past the engine.
    for (std::size_t s = 0; s < 2; ++s)
    {
        const float outwards = s == 0 ? -1.0f : 1.0f;
        const float reach = facing_deg <= 90.0f ? 0.370f : outwards == side ? 0.520f : 0.400f;
        MapGlobeSeat::Hand &hand = seat.hands[s];
        hand.grip = seat.hip + QVector3D(outwards * 0.130f, 0.215f, 0.275f);
        hand.thumb = QVector3D(-outwards * 0.95f, 0.0f, 0.30f).normalized();
        hand.reach = {-outwards * 0.15f, 0.10f, 0.95f};
        hand.fist = 0.12f;
        hand.elbow = {outwards * 0.45f, -0.60f, -0.50f};
        seat.feet[s] = {{seat.hip.x() + outwards * 0.095f, 1.122f, seat.hip.z() + reach}, 0.0f, {outwards * 0.10f, 0.90f, 0.40f}};
    }
    return seat;
}
}

std::vector<MapGlobeSeat> mapGlobePassengerSeats(MapGlobeVehicleKind kind)
{
    if (kind == MapGlobeVehicleKind::Motorbike)
    {
        // On the cushion behind the driver, hands at his waist, feet on the rear pegs.
        MapGlobeSeat seat = mapGlobeSeat(kind);
        seat.hip = {0.0f, 1.050f, -0.690f};
        seat.lean_deg = 9.0f;
        for (std::size_t side = 0; side < 2; ++side)
        {
            const float s = side == 0 ? -1.0f : 1.0f;
            MapGlobeSeat::Hand &hand = seat.hands[side];
            hand.grip = {s * 0.165f, 1.110f, -0.340f};
            hand.thumb = QVector3D(-s * 0.25f, 0.95f, -0.20f).normalized();
            hand.reach = {-s * 0.30f, 0.10f, 0.95f};
            hand.fist = 0.30f;
            hand.elbow = {s * 0.85f, -0.45f, -0.20f};
            seat.feet[side] = {{s * 0.225f, 0.512f, -0.350f}, -4.0f, {s * 0.60f, 0.45f, 0.70f}};
        }
        return {seat};
    }
    // The same seat on the right, feet on the floor and hands on the thighs.
    MapGlobeSeat seat = mapGlobeSeat(kind);
    seat.hip.setX(kind == MapGlobeVehicleKind::Sherp ? 0.395f : -seat.hip.x());
    const QVector3D thigh = kind == MapGlobeVehicleKind::DesertBuggy ? QVector3D(0.0f, 0.215f, 0.275f)
        : kind == MapGlobeVehicleKind::Buggy ? QVector3D(0.0f, 0.125f, 0.27f) : QVector3D(0.0f, 0.22f, 0.20f);
    for (std::size_t side = 0; side < 2; ++side)
    {
        const float s = side == 0 ? -1.0f : 1.0f;
        MapGlobeSeat::Hand &hand = seat.hands[side];
        hand.grip = seat.hip + thigh + QVector3D(s * 0.125f, 0.0f, 0.0f);
        hand.thumb = QVector3D(-s * 0.95f, 0.0f, 0.30f).normalized();
        hand.reach = QVector3D(-s * 0.25f, -0.12f, 0.95f);
        hand.fist = 0.12f;
        hand.elbow = QVector3D(s * 0.75f, -0.35f, -0.65f);
        MapGlobeSeat::Foot &foot = seat.feet[side];
        foot.ball.setX(seat.hip.x() + s * 0.10f);
        foot.knee.setX(s * 0.18f);
    }
    if (kind == MapGlobeVehicleKind::Buggy)
        for (MapGlobeSeat::Foot &foot : seat.feet)
        {
            foot.ball = {foot.ball.x(), 0.46f, 0.34f};
            foot.toe_up_deg = 0.0f;
        }
    std::vector<MapGlobeSeat> seats{seat};
    if (kind == MapGlobeVehicleKind::Sherp)
    {
        // Three on each bench. The engine is between the front ones, who turn back past it.
        for (const float side : {1.0f, -1.0f})
            seats.push_back(benchSeat(side, -0.76f, 90.0f));
        for (const float side : {1.0f, -1.0f})
            seats.push_back(benchSeat(side, -1.22f, 90.0f));
        for (const float side : {1.0f, -1.0f})
            seats.push_back(benchSeat(side, -0.17f, 150.0f));
    }
    return seats;
}

QVector3D mapGlobeTurnToSeat(const MapGlobeSeat &seat, QMatrix4x4 &basis)
{
    if (seat.facing_deg == 0.0f)
        return {};
    const QVector3D right = basis.column(0).toVector3D(), ahead = basis.column(1).toVector3D();
    const float c = std::cos(seat.facing_deg * Degrees), s = std::sin(seat.facing_deg * Degrees);
    const QVector3D turned_right = right * c - ahead * s, turned_ahead = ahead * c + right * s;
    basis.setColumn(0, QVector4D(turned_right, 0.0f));
    basis.setColumn(1, QVector4D(turned_ahead, 0.0f));
    // The hips stay where they are.
    return (right - turned_right) * seat.hip.x() + (ahead - turned_ahead) * seat.hip.z();
}

void mapGlobeTurnHandlebar(MapGlobeSeat &seat, const QVector3D &pivot, const QVector3D &axis, double steer_radians)
{
    if (!std::isfinite(steer_radians) || axis.lengthSquared() < 1.0e-6f)
        return;
    // GLB axes are the mirror image of the renderer's, so turns go the other way.
    const QQuaternion turn = QQuaternion::fromAxisAndAngle(axis.normalized(), -float(steer_radians * 180.0 / std::numbers::pi));
    for (MapGlobeSeat::Hand &hand : seat.hands)
    {
        hand.grip = pivot + turn.rotatedVector(hand.grip - pivot);
        hand.thumb = turn.rotatedVector(hand.thumb);
        hand.reach = turn.rotatedVector(hand.reach);
    }
    seat.twist_deg = -0.9f * float(steer_radians * 180.0 / std::numbers::pi);
}

namespace
{
class Sitter
{
public:
    Sitter(const MapGlobeVehicleAsset &source) : asset(source)
    {
        this->turned.resize(std::size_t(source.nodes.size()));
        this->placed.resize(std::size_t(source.nodes.size()));
        for (std::size_t i = 0; i < this->placed.size(); ++i)
            this->placed[i] = rest(int(i));
    }
    int joint(const QString &name) const
    {
        for (int node : this->asset.skin.nodes)
            if (this->asset.nodes.at(node).name == name)
                return node;
        return -1;
    }
    QVector3D rest(int node) const { return this->asset.nodes.at(node).transform.map(QVector3D()); }
    QVector3D at(int node) const { return this->placed[std::size_t(node)]; }
    QQuaternion turn(int node) const { return this->turned[std::size_t(node)]; }
    void set(int node, const QVector3D &place, const QQuaternion &rotation)
    {
        this->placed[std::size_t(node)] = place;
        this->turned[std::size_t(node)] = rotation;
    }
    // Carried by another joint as in the rest pose, then turned by itself.
    void attach(int node, int carrier, const QQuaternion &rotation)
    {
        set(node, at(carrier) + turn(carrier).rotatedVector(rest(node) - rest(carrier)), rotation);
    }
    // Everything not set explicitly follows its parent.
    std::vector<QMatrix4x4> matrices(const std::vector<bool> &fixed)
    {
        for (int i = 0; i < int(this->asset.nodes.size()); ++i)
        {
            const int parent = this->asset.nodes.at(i).parent;
            if (!fixed[std::size_t(i)] && parent >= 0)
                attach(i, parent, turn(parent));
        }
        std::vector<QMatrix4x4> result;
        for (int node : this->asset.skin.nodes)
        {
            QMatrix4x4 m;
            m.translate(at(node));
            m.rotate(turn(node));
            m.translate(-rest(node));
            result.push_back(m);
        }
        return result;
    }

private:
    const MapGlobeVehicleAsset &asset;
    std::vector<QQuaternion> turned;
    std::vector<QVector3D> placed;
};

}

std::vector<QMatrix4x4> mapGlobeSeatedPose(const MapGlobeVehicleAsset &asset, const MapGlobeSeat &seat, float figure_height_m)
{
    Sitter figure(asset);
    std::vector<bool> fixed(std::size_t(asset.nodes.size()), false);
    bool complete = true;
    const std::function<int(const char *)> find = [&](const char *name) {
        const int node = figure.joint(QString::fromLatin1(name));
        complete = complete && node >= 0;
        if (node >= 0)
            fixed[std::size_t(node)] = true;
        return node;
    };
    const std::array<int, 6> back{find("pelvis"), find("spine"), find("spine1"), find("spine2"), find("neck"), find("head")};
    struct Side { int clavicle, upper_arm, forearm, hand, thigh, calf, foot; };
    const std::array<Side, 2> sides{{
        {find("clavicle_L"), find("upper_arm_L"), find("forearm_L"), find("hand_L"), find("thigh_L"), find("calf_L"), find("foot_L")},
        {find("clavicle_R"), find("upper_arm_R"), find("forearm_R"), find("hand_R"), find("thigh_R"), find("calf_R"), find("foot_R")}}};
    const std::array<std::array<int, 2>, 2> knuckles{{{find("finger1_L"), find("finger4_L")}, {find("finger1_R"), find("finger4_R")}}};
    const std::array<int, 2> toes{find("toe_L"), find("toe_R")};
    if (!complete || asset.skin.inverseBind.size() != asset.skin.nodes.size())
        return {};
    // Toes go with the foot; fingers are curled below.
    for (const std::array<int, 2> &pair : knuckles)
        for (int node : pair)
            fixed[std::size_t(node)] = false;
    for (int node : toes)
        fixed[std::size_t(node)] = false;

    const std::function<QQuaternion(float)> leaning = [](float degrees) {
        return QQuaternion::fromAxisAndAngle(1, 0, 0, degrees);
    };
    // Where the hands have to be does not depend on the back.
    struct Grasp { QVector3D palm_rest, inside_rest, wrist; QQuaternion grip; };
    const std::function<Grasp(std::size_t)> grasp = [&](std::size_t s) {
        const Side &limb = sides[s];
        const float outwards = s == 0 ? -1.0f : 1.0f;
        const MapGlobeSeat::Hand &hold = seat.hands[s];
        Grasp result;
        // Hand: from the wrist to the knuckles, and towards the thumb.
        result.palm_rest = 0.5f * (figure.rest(knuckles[s][0]) + figure.rest(knuckles[s][1])) - figure.rest(limb.hand);
        const QVector3D thumb_rest = across(figure.rest(knuckles[s][0]) - figure.rest(knuckles[s][1]), result.palm_rest);
        result.grip = aligning(result.palm_rest, thumb_rest, across(hold.reach, hold.thumb), hold.thumb);
        result.inside_rest = QVector3D::crossProduct(result.palm_rest, thumb_rest).normalized() * outwards;
        result.wrist = hold.grip - result.grip.rotatedVector(result.palm_rest * 0.96f + result.inside_rest * (0.020f + 0.014f * hold.fist));
        return result;
    };
    const std::array<Grasp, 2> held{grasp(0), grasp(1)};
    const std::function<float(std::size_t)> armLength = [&](std::size_t s) {
        const Side &limb = sides[s];
        return (figure.rest(limb.forearm) - figure.rest(limb.upper_arm)).length() + (figure.rest(limb.hand) - figure.rest(limb.forearm)).length();
    };
    // Shoulder and turn of the collar bone, brought forwards by some degrees.
    // The collar bones hang on the neck in this skeleton, but move with the chest.
    const std::function<QVector3D(std::size_t, float, QQuaternion *, QVector3D *)> shoulderAt =
        [&](std::size_t s, float forwards, QQuaternion *shrug, QVector3D *collar) {
        const Side &limb = sides[s];
        const QQuaternion chest = figure.turn(back[3]);
        *collar = figure.at(back[3]) + chest.rotatedVector(figure.rest(limb.clavicle) - figure.rest(back[3]));
        *shrug = QQuaternion::fromAxisAndAngle(0, 1, 0, s == 0 ? forwards : -forwards) * chest;
        return *collar + shrug->rotatedVector(figure.rest(limb.upper_arm) - figure.rest(limb.clavicle));
    };

    // The pelvis tips back on a seat, the back is a little round, and the
    // head stays upright whatever the back does.
    QVector3D hips = seat.hip;
    const std::function<void(float, float)> sit = [&](float lean, float round) {
        const std::array<float, 6> angle{lean - 8.0f - round, lean - 6.0f - round * 0.6f, lean, lean + 5.0f + round * 0.7f,
                                         lean * 0.55f + 3.0f + round * 0.3f, lean * 0.12f};
        // The hips stay, the head looks where he rides.
        constexpr std::array<float, 6> Twisted{0.0f, 0.30f, 0.65f, 1.0f, 0.55f, 0.15f};
        figure.set(back[0], hips, leaning(angle[0]));
        for (std::size_t i = 1; i < back.size(); ++i)
            figure.attach(back[i], back[i - 1], leaning(angle[i]) * QQuaternion::fromAxisAndAngle(0, 1, 0, Twisted[i] * seat.twist_deg));
    };
    const float above_head = std::max(0.0f, figure_height_m - figure.rest(back[5]).y());
    float lean = seat.lean_deg, round = 0.0f;
    sit(lean, round);
    while (figure.at(back[5]).y() + above_head > seat.headroom_y && (lean > seat.most_lean_deg || round < 20.0f)
           && seat.most_lean_deg < 0.0f)
    {
        lean = std::max(seat.most_lean_deg, lean - 1.0f);
        round = std::min(20.0f, round + 1.0f);
        sit(lean, round);
    }
    // Short arms: bend forwards, without a roof from the hips, otherwise
    // only the back, so that the head stays where it fits.
    const std::function<bool()> reaches = [&]() {
        for (std::size_t s = 0; s < 2; ++s)
        {
            QQuaternion shrug;
            QVector3D collar;
            if ((held[s].wrist - shoulderAt(s, 18.0f, &shrug, &collar)).length() > 0.96f * armLength(s))
                return false;
        }
        return true;
    };
    // Small steps: a turning handlebar must not make the figure jerk.
    for (int more = 0; more < 160 && !reaches(); ++more)
    {
        if (seat.most_lean_deg < 0.0f && round < 28.0f)
            round += 0.25f;
        else
        {
            lean += 0.25f;
            // Far from the grips he also slides towards them on the saddle.
            constexpr float MostSlideM = 0.085f, FromDeg = 11.0f, OverDeg = 9.0f;
            const float far = std::clamp((lean - seat.lean_deg - FromDeg) / OverDeg, 0.0f, 1.0f);
            hips = seat.hip + QVector3D(0.0f, 0.0f, MostSlideM * far * far * (3.0f - 2.0f * far));
        }
        sit(lean, round);
    }

    for (std::size_t s = 0; s < 2; ++s)
    {
        const Side &limb = sides[s];
        // --- Leg: the ball of the foot on its pedal, the rest follows.
        const MapGlobeSeat::Foot &foot = seat.feet[s];
        const QQuaternion sole = QQuaternion::fromAxisAndAngle(1, 0, 0, -foot.toe_up_deg);
        const QVector3D ball(figure.rest(toes[s]).x(), 0.0f, figure.rest(toes[s]).z());
        const QVector3D hip = hips + figure.turn(back[0]).rotatedVector(figure.rest(limb.thigh) - figure.rest(back[0]));
        QVector3D ankle = foot.ball - sole.rotatedVector(ball - figure.rest(limb.foot));
        const QVector3D thigh_rest = figure.rest(limb.calf) - figure.rest(limb.thigh);
        const QVector3D calf_rest = figure.rest(limb.foot) - figure.rest(limb.calf);
        const QVector3D knee = bend(hip, ankle, thigh_rest.length(), calf_rest.length(), foot.knee);
        const QVector3D knee_side = across(knee - 0.5f * (hip + ankle), ankle - hip);
        figure.set(limb.thigh, hip, aligning(thigh_rest, {0, 0, 1}, knee - hip, knee_side));
        figure.set(limb.calf, knee, aligning(calf_rest, {0, 0, 1}, ankle - knee, knee_side));
        figure.set(limb.foot, ankle, sole);

        // --- Arm
        const MapGlobeSeat::Hand &hold = seat.hands[s];
        const QVector3D upper_rest = figure.rest(limb.forearm) - figure.rest(limb.upper_arm);
        const QVector3D lower_rest = figure.rest(limb.hand) - figure.rest(limb.forearm);
        const QQuaternion grip = held[s].grip;
        QVector3D wrist = held[s].wrist;
        // Shoulders come forwards with the arms, more so if these are too short.
        QQuaternion shrug;
        QVector3D collar, shoulder;
        for (float forwards = 9.0f; forwards <= 33.0f; forwards += 0.5f)
        {
            shoulder = shoulderAt(s, forwards, &shrug, &collar);
            if ((wrist - shoulder).length() <= 0.96f * armLength(s))
                break;
        }
        figure.set(limb.clavicle, collar, shrug);
        const QVector3D elbow = bend(shoulder, wrist, upper_rest.length(), lower_rest.length(), hold.elbow);
        const QVector3D elbow_side = across(elbow - 0.5f * (shoulder + wrist), wrist - shoulder);
        figure.set(limb.upper_arm, shoulder, aligning(upper_rest, {0, 0, -1}, elbow - shoulder, elbow_side));
        QQuaternion lower = aligning(lower_rest, {0, 0, -1}, wrist - elbow, elbow_side);
        // The forearm takes over half of the hand's twist, as the bones do.
        const QVector3D axis = (wrist - elbow).normalized();
        const QQuaternion apart = grip * lower.conjugated();
        const float twist = 2.0f * std::atan2(QVector3D::dotProduct(apart.vector(), axis), apart.scalar());
        lower = QQuaternion::fromAxisAndAngle(axis, 0.5f * std::remainder(twist, 2.0f * float(std::numbers::pi)) / Degrees) * lower;
        figure.set(limb.forearm, elbow, lower);
        figure.set(limb.hand, wrist, grip);

        // --- Fingers curl around the grip, about the axis towards the thumb.
        const QVector3D knuckle_axis = QVector3D::crossProduct(held[s].palm_rest, held[s].inside_rest).normalized();
        const QString suffix = s == 0 ? QStringLiteral("_L") : QStringLiteral("_R");
        for (int finger = 0; finger < 5; ++finger)
        {
            const std::array<float, 3> curl = finger == 0 ? std::array<float, 3>{14.0f, 30.0f, 30.0f} : std::array<float, 3>{58.0f, 68.0f, 42.0f};
            float angle = 0.0f;
            int parent = limb.hand;
            for (int part = 0; part < 3; ++part)
            {
                const QString name = QStringLiteral("finger%1").arg(finger) + (part == 0 ? QString() : QString::number(part)) + suffix;
                const int node = figure.joint(name);
                if (node < 0)
                    break;
                angle += curl[std::size_t(part)] * (0.25f + 0.75f * hold.fist);
                figure.attach(node, parent, grip * QQuaternion::fromAxisAndAngle(knuckle_axis, angle));
                fixed[std::size_t(node)] = true;
                parent = node;
            }
        }
    }
    return figure.matrices(fixed);
}
