#include "map/render/map_globe_character.h"
#include "map/render/map_globe_idling.h"

#include <cmath>
#include <cstdio>
#include <functional>
#include <set>

// What a config says about a figure's clips, and what somebody then does who stands still.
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

const std::vector<MapGlobeFigureClip> Clips{{"idle", 4.0}, {"walk", 1.0}, {"run", 0.6}, {"air", 1.0}, {"a", 5.0}, {"b", 7.0}, {"c", 6.0},
                                            {"wave", 3.0}, {"nod", 2.0}, {"yawn", 4.0}};
const char *const Good = R"({"version": 1, "idle": {"playerAfterS": 5,
    "rest": {"changeAfterS": [4, 8], "clips": ["a", {"name": "b", "weight": 2}, {"name": "c"}]},
    "gestures": {"everyS": [3, 6], "clips": [{"name": "wave"}, {"name": "nod", "weight": 3}, {"name": "yawn", "weight": 0.5}]}}})";

void config()
{
    QStringList problems;
    MapGlobeFigureConfig read = mapGlobeReadFigureConfig({}, Clips, problems);
    check(!read.idles() && problems.isEmpty(), "nothing without a file");
    read = mapGlobeReadFigureConfig(Good, Clips, problems);
    check(problems.isEmpty() && read.rests.size() == 3 && read.gestures.size() == 3 && read.rests[1].clip == 5 && read.rests[1].weight == 2.0
              && read.rest_s.least == 4.0 && read.gesture_every_s.most == 6.0 && read.player_after_s == 5.0, "reads it all");
    read = mapGlobeReadFigureConfig(R"({"idle": {"rest": {"clips": ["a", "nobody"], "changeAfterS": [9, 2]},
        "gestures": {"clips": [{"name": "nod", "weight": -1}, {"name": "wave", "weight": 0}]}}})", Clips, problems);
    check(problems.size() == 3 && read.rests.size() == 1 && read.gestures.empty() && read.rest_s.least == 10.0, "leaves out what is wrong", problems.size());
    problems.clear();
    read = mapGlobeReadFigureConfig("{\n\"idle\": {\n\"rest\": oops}}", Clips, problems);
    check(!read.idles() && problems.size() == 1 && problems.front().contains("line 3"), "says where it cannot be read");
    problems.clear();
    check(!mapGlobeReadFigureConfig(R"({"version": 2, "idle": {"rest": {"clips": ["a"]}}})", Clips, problems).idles() && problems.size() == 1, "another version");
}

void idling()
{
    QStringList problems;
    std::vector<double> durations;
    for (const MapGlobeFigureClip &clip : Clips)
        durations.push_back(clip.duration);
    MapGlobeIdling one, other;
    for (MapGlobeIdling *const who : {&one, &other})
        who->use(mapGlobeReadFigureConfig(Good, Clips, problems), durations);
    one.begin(7);
    other.begin(8);
    std::set<int> rests, gestures;
    int last_rest = -1, last_gesture = -1, same_twice = 0, both = 0, made = 0;
    double jump = 0.0;
    std::array<MapGlobeIdling::Layer, 3> before = one.layers();
    for (int i = 0; i < 60 * 600; ++i)
    {
        one.advance(1.0 / 60.0, true);
        other.advance(1.0 / 60.0, true);
        rests.insert(one.rest());
        if (one.gesture() >= 0 && last_gesture < 0)
        {
            ++made;
            static int previous = -1;
            same_twice += one.gesture() == previous;
            previous = one.gesture();
            gestures.insert(previous);
        }
        both += one.gesture() >= 0 && one.gesture() == other.gesture() && one.rest() == other.rest();
        const std::array<MapGlobeIdling::Layer, 3> now = one.layers();
        for (std::size_t k = 1; k < now.size(); ++k)
            if (now[k].clip == before[k].clip)
                jump = std::max(jump, std::abs(now[k].share - before[k].share));
            else if (now[k].clip >= 0 && last_rest >= 0)
                jump = std::max(jump, now[k].share);
            else if (k == 2)
                jump = std::max(jump, before[k].share);
        before = now;
        last_rest = one.rest();
        last_gesture = one.gesture();
    }
    check(rests == std::set<int>{4, 5, 6} && gestures == std::set<int>{7, 8, 9}, "does everything");
    check(made > 50 && made < 160 && same_twice == 0, "now and then, and never the same twice", made);
    check(both < 60 * 120, "not what others do", both);
    check(jump < 0.06, "goes over gradually", jump);

    while (one.gesture() < 0)
        one.advance(1.0 / 60.0, true);
    for (int i = 0; i < 30; ++i)
        one.advance(1.0 / 60.0, true);
    for (int i = 0; i < 24; ++i)
        one.advance(1.0 / 60.0, false);
    check(one.gesture() < 0 && one.rest() < 0, "stops at once");
    for (int i = 0; i < 30; ++i)
        one.advance(1.0 / 60.0, true);
    check(one.rest() >= 0 && one.gesture() < 0, "begins with a resting pose");
}

MapGlobeVehicleAsset figure()
{
    MapGlobeVehicleAsset asset;
    MapGlobeVehicleNode node;
    node.name = QStringLiteral("pelvis");
    asset.nodes.append(node);
    asset.skin.nodes.push_back(0);
    asset.skin.inverseBind.push_back({});
    float height = 1.0f;
    for (const MapGlobeFigureClip &clip : Clips)
    {
        // Each clip has its own height, so that the pose tells which one is played.
        MapGlobeVehicleClip own;
        own.name = clip.name;
        own.duration = float(clip.duration);
        MapGlobeVehicleClipChannel channel;
        channel.node = 0;
        channel.path = MapGlobeVehicleClipChannel::Path::Translation;
        channel.times = {0.0f, own.duration};
        const float at = clip.name.size() == 1 ? 2.0f : clip.name == "wave" || clip.name == "nod" || clip.name == "yawn" ? 3.0f : height;
        channel.values = {QVector4D(0, at, 0, 0), QVector4D(0, at, 0, 0)};
        own.channels.push_back(channel);
        asset.clips.push_back(own);
    }
    QStringList problems;
    asset.config = mapGlobeReadFigureConfig(Good, Clips, problems);
    return asset;
}

void animator()
{
    const MapGlobeVehicleAsset asset = figure();
    const std::function<double(const MapGlobeCharacterAnimator &)> height = [&asset](const MapGlobeCharacterAnimator &who)
    {
        return double(who.skinMatrices(asset).front().map(QVector3D()).y());
    };
    MapGlobeCharacterAnimator person, player;
    player.idleAsPlayer(true);
    for (MapGlobeCharacterAnimator *const who : {&person, &player})
    {
        who->useStridesOf(asset);
        who->reset(0.0);
    }
    for (int i = 0; i < 60 * 2; ++i)
        for (MapGlobeCharacterAnimator *const who : {&person, &player})
            who->advance(1.0 / 60.0, 0.0, 0.0, false);
    check(height(person) > 1.99, "rests", height(person));
    check(std::abs(height(player) - 1.0) < 1e-4, "the player not yet", height(player));
    for (int i = 0; i < 60 * 5; ++i)
        player.advance(1.0 / 60.0, 0.0, 0.0, false);
    check(height(player) > 1.99, "after a while he as well", height(player));
    for (int i = 0; i < 60; ++i)
        player.advance(1.0 / 60.0, 0.0, 1.5 / 60.0, false);
    check(std::abs(height(player) - 1.0) < 1e-3, "walks", height(player));
    for (int i = 0; i < 60 * 3; ++i)
        person.advance(1.0 / 60.0, 0.0, 0.0, false);
    person.setCrouch(1.0);
    for (int i = 0; i < 60; ++i)
        person.advance(1.0 / 60.0, 0.0, 0.0, false);
    check(person.idlesBy().rest() < 0, "not while he crouches");
}
}

int main()
{
    config();
    idling();
    animator();
    if (failures == 0)
        std::puts("Idling tests passed");
    return failures == 0 ? 0 : 1;
}
