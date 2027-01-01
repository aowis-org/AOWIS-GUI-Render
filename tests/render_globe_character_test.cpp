#include "map/render/map_globe_character.h"
#include "map/render/map_globe_walking_motion.h"

#include <cmath>
#include <cstdio>
#include <functional>

namespace
{
int failures = 0;
void check(bool ok, const char *what)
{
    if (ok)
        return;
    std::fprintf(stderr, "FAIL: %s\n", what);
    ++failures;
}
bool near(double a, double b, double tolerance)
{
    return std::abs(a - b) <= tolerance;
}

// One joint whose height tells which clip and which moment is shown.
MapGlobeVehicleAsset fixture()
{
    MapGlobeVehicleAsset asset;
    MapGlobeVehicleNode root;
    root.name = QStringLiteral("hips");
    asset.nodes = {root};
    asset.skin.nodes = {0};
    asset.skin.inverseBind = {QMatrix4x4()};
    const std::array<std::pair<const char *, float>, 4> clips{{{"idle", 0.0f}, {"walk", 1.0f}, {"run", 2.0f}, {"air", 5.0f}}};
    for (const std::pair<const char *, float> &entry : clips)
    {
        MapGlobeVehicleClipChannel height;
        height.node = 0;
        height.path = MapGlobeVehicleClipChannel::Path::Translation;
        height.times = {0.0f, 1.0f};
        height.values = {QVector4D(0, entry.second, 0, 0), QVector4D(entry.second > 0 ? 1 : 0, entry.second, 0, 0)};
        MapGlobeVehicleClip clip;
        clip.name = QString::fromLatin1(entry.first);
        clip.duration = 1.0f;
        clip.channels = {height};
        asset.clips.push_back(clip);
    }
    return asset;
}

double height(const MapGlobeCharacterAnimator &animator, const MapGlobeVehicleAsset &asset)
{
    const std::vector<QMatrix4x4> matrices = animator.skinMatrices(asset);
    return matrices.size() == 1 ? double(matrices[0](1, 3)) : -1.0;
}

void walk(MapGlobeCharacterAnimator &animator, double seconds, double east_mps, double north_mps, bool airborne = false)
{
    for (int i = 0; i < int(std::lround(seconds * 60)); ++i)
        animator.advance(1.0 / 60, east_mps / 60, north_mps / 60, airborne);
}
}

int main()
{
    using namespace MapGlobeWalkingMotion;
    const MapGlobeVehicleAsset asset = fixture();
    MapGlobeCharacterAnimator animator;
    animator.reset(90.0);
    check(near(height(animator, asset), 0.0, 1e-6) && animator.headingDeg() == 90.0, "stands still");
    walk(animator, 1.0, 0.0, WalkSpeedMps);
    check(near(height(animator, asset), 1.0, 0.01), "walks at walking speed");
    check(near(animator.headingDeg(), 0.0, 0.5), "turns to where he walks");
    // One stride further the pose repeats: the feet do not slide.
    const double phase = animator.phase();
    for (int i = 0; i < 90; ++i)
        animator.advance(0.01, 0.0, MapGlobeCharacterAnimator::WalkStrideM / 90, false);
    check(near(std::remainder(animator.phase() - phase, 1.0), 0.0, 0.01), "one stride, one loop");
    walk(animator, 1.0, RunSpeedMps, 0.0);
    check(near(height(animator, asset), 2.0, 0.01) && near(animator.headingDeg(), 90.0, 0.5), "runs at running speed");
    walk(animator, 0.05, RunSpeedMps, 0.0, true);
    check(animator.airShare() == 0.0, "a bump is no jump");
    walk(animator, 0.6, RunSpeedMps, 0.0, true);
    check(near(height(animator, asset), 5.0, 0.01), "jumps");
    walk(animator, 1.0, 0.0, 0.0);
    check(near(height(animator, asset), 0.0, 0.01) && near(animator.headingDeg(), 90.0, 0.5), "stops and keeps facing");
    // Turns the short way over the back.
    animator.reset(170.0);
    walk(animator, 0.1, -1.6 * std::sin(0.17), -1.6 * std::cos(0.17));
    check(std::abs(animator.headingDeg()) > 169.0, "short way round");
    // Uneven frames, no time, placed elsewhere.
    animator.reset(0.0);
    animator.advance(0.0, 1.0, 1.0, false);
    animator.advance(1.0 / 60, 500.0, 0.0, false);
    check(animator.speedMps() == 0.0, "teleport is no step");
    for (int i = 0; i < 240; ++i)
        animator.advance(1.0 / 120, 0.0, i % 2 ? 0.0 : 1.6 / 60, false);
    check(near(animator.speedMps(), 1.6, 0.12), "steady at uneven physics steps");
    // Down on hands and knees, then flat, and back the same way.
    MapGlobePosture posture;
    const std::function<void(MapGlobeStance, double)> settle = [&posture](MapGlobeStance stance, double seconds) {
        for (int i = 0; i < int(std::lround(seconds * 60)); ++i)
            posture.advance(stance, 1.0 / 60);
    };
    settle(MapGlobeStance::Prone, 0.4);
    check(posture.low() > 0.1 && posture.flatness() == 0.0, "onto the knees first");
    settle(MapGlobeStance::Prone, 1.2);
    check(posture.low() == 1.0 && posture.flatness() == 1.0, "flat");
    settle(MapGlobeStance::Upright, 0.2);
    check(posture.low() == 1.0 && posture.flatness() < 1.0, "off the belly first");
    settle(MapGlobeStance::Upright, 1.5);
    check(posture.low() == 0.0 && posture.flatness() == 0.0 && !posture.advance(MapGlobeStance::Upright, 1.0), "on his feet");
    MapGlobeVehicleAsset crawler = asset;
    for (const std::pair<const char *, float> &entry : {std::pair<const char *, float>{"crawl", 7.0f}, {"prone", 9.0f}})
    {
        MapGlobeVehicleClip clip = asset.clips[1];
        clip.name = QString::fromLatin1(entry.first);
        clip.stride = entry.second / 10.0f;
        for (QVector4D &value : clip.channels[0].values)
            value.setY(entry.second);
        crawler.clips.push_back(clip);
    }
    MapGlobeCharacterAnimator low;
    low.useStridesOf(crawler);
    low.reset(0.0);
    posture.settle(MapGlobeStance::AllFours);
    low.setPosture(posture);
    check(near(height(low, crawler), 7.0, 1e-4), "on all fours, also without moving");
    walk(low, 1.0, 0.0, AllFoursSpeedMps);
    const double knee = low.phase();
    walk(low, 0.5, 0.0, AllFoursSpeedMps);
    check(near(std::remainder(low.phase() - knee - 0.5 * AllFoursSpeedMps / 0.7, 1.0), 0.0, 0.01), "one crawled stride, one loop");
    posture.settle(MapGlobeStance::Prone);
    low.setPosture(posture);
    check(near(height(low, crawler), 9.0, 1e-4), "prone");
    // A figure without these clips crouches; here it has no legs to do so.
    check(low.skinMatrices(asset).size() == 1, "clips on the ground are optional");
    // Jumping: the clips are followed from taking off to landing, whatever the flight is like.
    MapGlobeVehicleAsset jumper = asset;
    for (const std::pair<const char *, float> &entry : {std::pair<const char *, float>{"jump", 20.0f}, {"leap", 30.0f}, {"leap_mirrored", 40.0f}})
    {
        MapGlobeVehicleClip clip = asset.clips[1];
        clip.name = QString::fromLatin1(entry.first);
        clip.duration = 1.0f;
        clip.takeoff = 0.3f;
        clip.landing = 0.7f;
        for (QVector4D &value : clip.channels[0].values)
            value.setY(entry.second);
        jumper.clips.push_back(clip);
    }
    const std::function<double(double, double, double)> fly = [&](double speed, double north_phase, double floor_m) {
        MapGlobeCharacterAnimator one;
        one.useStridesOf(jumper);
        one.reset(0.0);
        walk(one, 1.0, 0.0, speed);
        for (int i = 0; i < 200 && speed > 0.0 && std::abs(std::remainder(one.phase() - north_phase, 1.0)) > 0.06; ++i)
            walk(one, 1.0 / 60, 0.0, speed);
        double highest = 0.0, up = 4.5, at = 0.0, last = -1.0, shown = 0.0;
        bool onwards = true;
        for (int i = 0; i < 180; ++i)
        {
            const bool airborne = at > floor_m || up > 0.0;
            one.advance(1.0 / 60, 0.0, speed / 60, airborne, airborne ? up : 0.0);
            at += up / 60;
            up -= 9.81 / 60;
            if (airborne)
            {
                onwards = onwards && one.jumpProgress() >= last - 1e-9;
                last = one.jumpProgress();
                if (one.jumpShare() > 0.99 && one.airShare() < 0.01)
                    shown = height(one, jumper);
            }
            highest = std::max(highest, one.airShare());
        }
        check(onwards && last > 0.9 && last < 1.0, "the flight is followed to its end");
        check((floor_m < -5.0) == (highest > 0.9), "a deep fall is no jump any more");
        check(one.jumpShare() == 0.0 && near(height(one, jumper), height(one, asset), 1e-4), "landed and goes on");
        return shown;
    };
    check(near(fly(0.0, 0.0, 0.0), 20.0, 0.1), "jumps on the spot");
    check(near(fly(RunSpeedMps, 0.25, 0.0), 40.0, 0.1), "off the right foot");
    check(near(fly(RunSpeedMps, 0.75, 0.0), 30.0, 0.1), "off the left foot");
    fly(RunSpeedMps, 0.25, -20.0);
    MapGlobeCharacterAnimator ready;
    ready.useStridesOf(jumper);
    ready.reset(0.0);
    ready.prepareJump(0.5);
    ready.advance(1.0 / 60, 0.0, 0.0, false);
    check(ready.jumpShare() > 0.3 && ready.jumpProgress() < 0.0, "bends his knees first");
    ready.prepareJump(0.0);
    walk(ready, 1.5, 0.0, 0.0);
    check(ready.jumpShare() == 0.0, "and straightens up if nothing comes of it");
    // A figure with other clips brings its own strides.
    MapGlobeVehicleAsset taller = asset;
    taller.clips[1].stride = 2.4f;
    MapGlobeCharacterAnimator other;
    other.useStridesOf(taller);
    other.reset(0.0);
    walk(other, 1.0, 0.0, WalkSpeedMps);
    const double before = other.phase();
    walk(other, 0.5, 0.0, WalkSpeedMps);
    check(near(std::remainder(other.phase() - before - 0.5 * WalkSpeedMps / 2.4, 1.0), 0.0, 0.01), "own stride, kept by reset");
    // Breath: heavier the more he does, within limits, and back to calm.
    const std::function<MapGlobeExertion(double, double, double)> after = [](double speed, double climb, double seconds)
    {
        MapGlobeExertion one;
        for (int i = 0; i < int(seconds * 60); ++i)
            one.advance(1.0 / 60, {speed, climb, 0.0, false, true});
        return one;
    };
    const MapGlobeExertion standing = after(0.0, 0.0, 60.0), strolling = after(WalkSpeedMps, 0.0, 300.0), uphill = after(WalkSpeedMps, 1.0, 60.0),
                           short_run = after(RunSpeedMps, 0.0, 10.0), long_run = after(RunSpeedMps, 0.0, 60.0), endless = after(RunSpeedMps, 3.0, 600.0);
    check(near(standing.breathsPerMinute(), MapGlobeExertion::CalmPerMinute, 0.01) && standing.exhaustion() == 0.0, "calm at rest");
    check(strolling.level() > 0.1 && strolling.level() < 0.25 && strolling.exhaustion() == 0.0, "a walk does not wear him out");
    check(uphill.level() > strolling.level() + 0.1, "uphill is harder");
    check(short_run.level() > 0.3 && short_run.level() < 0.7 && short_run.exhaustion() < 0.5, "a short run is felt");
    check(long_run.level() > 0.9 && long_run.exhaustion() > 0.9, "a long one exhausts");
    check(endless.level() <= 1.0 && endless.breathsPerMinute() <= MapGlobeExertion::HeaviestPerMinute, "there is a limit");
    MapGlobeExertion jumping;
    for (int i = 0; i < 20 * 60; ++i)
        jumping.advance(1.0 / 60, {0.0, i % 60 < 55 ? 4.5 - 9.81 * (i % 60) / 60.0 : 0.0, 0.0, i % 60 < 55, true});
    check(jumping.level() > 0.3 && jumping.exhaustion() > 0.2, "jumping counts");
    double least = 1.0, most = 0.0;
    int breaths = 0;
    bool in = false;
    MapGlobeExertion recovering = long_run;
    double bent = 0.0, hands_on_hips = 0.0;
    for (int i = 0; i < 90 * 60; ++i)
    {
        recovering.advance(1.0 / 60, {0.0, 0.0, 0.0, false, true});
        bent += recovering.onKnees() > 0.99 ? 1.0 / 60 : 0.0;
        hands_on_hips += recovering.onHips() > 0.99 ? 1.0 / 60 : 0.0;
        check(recovering.onKnees() + recovering.onHips() < 1.2, "one after the other");
        if (i >= 60 * 60)
            continue;
        least = std::min(least, recovering.breath());
        most = std::max(most, recovering.breath());
        breaths += recovering.breath() > 0.05 && !in ? 1 : 0;
        in = recovering.breath() > 0.05;
    }
    check(least < 0.01 && most > 0.8 && most <= 1.0 && breaths > 18 && breaths < 40, "breathes in and out");
    check(bent > 8.0 && bent < 25.0 && hands_on_hips > 4.0 && recovering.onKnees() == 0.0 && recovering.onHips() == 0.0 && recovering.level() < 0.1,
          "bends over, straightens up and recovers");
    MapGlobeExertion going_on = long_run;
    for (int i = 0; i < 180; ++i)
        going_on.advance(1.0 / 60, {0.0, 0.0, 0.0, false, true});
    check(going_on.onKnees() > 0.99, "out of breath");
    for (int i = 0; i < 24; ++i)
        going_on.advance(1.0 / 60, {WalkSpeedMps, 0.0, 0.0, false, true});
    check(going_on.onKnees() == 0.0, "off at once");
    MapGlobeVehicleAsset incomplete = asset;
    incomplete.clips.pop_back();
    check(animator.skinMatrices(incomplete).empty(), "missing clip is reported");
    if (failures == 0)
        std::puts("Globe character tests passed");
    return failures == 0 ? 0 : 1;
}
