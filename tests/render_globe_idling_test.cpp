#include "map/render/map_globe_character.h"
#include "map/render/map_globe_figure_variant.h"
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

void menu()
{
    QStringList problems;
    check(mapGlobeReadFigureConfig(Good, Clips, problems).animation_groups.empty(), "no menu unless asked for");
    const QByteArray json = R"({"animations": {"menu": true, "groups": [{"name": "Dances", "clips": ["a", {"name": "nod", "title": "Yes", "repeat": false}, "nobody"]}]},
        "idle": {"rest": {"clips": ["a", "b"]}, "gestures": {"clips": ["nod", {"name": "wave", "weight": 0}, "yawn"]}}})";
    const MapGlobeFigureConfig read = mapGlobeReadFigureConfig(json, Clips, problems);
    check(problems.size() == 1 && read.animation_groups.size() == 3, "groups", double(read.animation_groups.size()));
    if (read.animation_groups.size() != 3)
        return;
    const std::vector<MapGlobeFigureConfig::AnimationGroup> &groups = read.animation_groups;
    check(groups[0].name == "Dances" && groups[0].animations.size() == 2 && groups[0].animations[0].title == "A" && groups[0].animations[0].repeats
              && groups[0].animations[1].title == "Yes" && !groups[0].animations[1].repeats, "those of the file");
    check(groups[1].name == "Gestures" && groups[1].animations.size() == 2 && !groups[1].animations[0].repeats, "gestures, each clip once");
    check(groups[2].name == "Poses" && groups[2].animations.size() == 1 && groups[2].animations[0].clip == 5 && groups[2].animations[0].repeats, "poses");
}

void chosen()
{
    QStringList problems;
    std::vector<double> durations;
    for (const MapGlobeFigureClip &clip : Clips)
        durations.push_back(clip.duration);
    for (const char *const json : {Good, ""})
    {
        MapGlobeIdling who;
        who.use(mapGlobeReadFigureConfig(json, Clips, problems), durations);
        const std::function<void(double, bool)> run = [&who](double seconds, bool free)
        {
            std::array<MapGlobeIdling::Layer, 5> before = who.layers();
            for (double t = 0.0; t < seconds; t += 1.0 / 60.0)
            {
                who.advance(1.0 / 60.0, free);
                const std::array<MapGlobeIdling::Layer, 5> now = who.layers();
                check(now[4].clip != before[4].clip || std::abs(now[4].share - before[4].share) < 0.1, "no jerk", now[4].share - before[4].share);
                before = now;
            }
        };
        who.play(4, true);
        run(1.0, false);
        check(who.playing() && who.layers()[4].share == 0.0, "waits until he stands");
        run(20.0, true);
        check(who.animation() == 4 && who.layers()[4].share == 1.0, "goes on and on");
        who.play(7, false);
        run(1.5, true);
        check(who.animation() == 7 && who.layers()[4].share == 1.0, "another one");
        run(3.0, true);
        check(!who.playing(), "once");
        who.play(4, true);
        run(3.0, true);
        who.stop();
        check(who.animation() < 0, "stopped");
        run(1.0, true);
        check(!who.playing(), "and gone");
        who.play(4, true);
        run(3.0, true);
        run(0.5, false);
        check(!who.playing(), "ends when he walks");
        run(5.0, true);
        check(!who.playing(), "and does not come back");
        who.play(4, true);
        run(4.0, false);
        check(!who.playing(), "does not wait for ever");
        who.play(99, true);
        check(!who.playing(), "no such clip");
    }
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
    std::array<MapGlobeIdling::Layer, 5> before = one.layers();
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
        const std::array<MapGlobeIdling::Layer, 5> now = one.layers();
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

namespace
{
void variants()
{
    const QByteArray json = R"({"version": 1,
        "idle": {"rest": {"clips": ["wave"]}},
        "variants": [
            {"id": "coat", "name": "Coat"},
            {"id": "summer", "name": "Summer", "without": ["cloth", "nothing"], "colors": {"shirt": "#ff0000", "hat": "red?"},
             "idle": {"rest": {"clips": ["nod"]}, "playerAfterS": 3}},
            {"id": "summer"}, {"id": "../x"}]})";
    QStringList problems;
    const std::vector<MapGlobeFigureVariant> list = mapGlobeReadFigureVariants(json, problems).all;
    check(list.size() == 2 && problems.size() == 3, "two of them, and what is wrong is told", double(problems.size()));
    check(mapGlobeFigureVariant(list, "summer") == &list[1] && mapGlobeFigureVariant(list, "gone") == &list[0]
        && !mapGlobeFigureVariant({}, "coat"), "by id, or the first");
    check(mapGlobeReadFigureVariants("{}", problems).all.empty() && !mapGlobeReadFigureVariants({}, problems).choice(), "without any");
    check(mapGlobeReadFigureConfig(json, Clips, problems, "coat").rests.size() == 1
        && Clips[std::size_t(mapGlobeReadFigureConfig(json, Clips, problems, "coat").rests[0].clip)].name == "wave", "idles like all");
    const MapGlobeFigureConfig own = mapGlobeReadFigureConfig(json, Clips, problems, "summer");
    check(own.rests.size() == 1 && Clips[std::size_t(own.rests[0].clip)].name == "nod" && own.player_after_s == 3.0, "or in a way of its own");

    QStringList wrong;
    const MapGlobeFigureVariants more = mapGlobeReadFigureVariants(R"({"variants": [{"id": "a", "name": "A", "without": ["x"]}, {"id": "b"}],
        "options": [{"id": "hat", "name": "Hat", "parts": ["hat"]}, {"id": "hat", "parts": ["y"]}, {"id": "bag", "parts": ["bag", "strap"]}]})", wrong);
    check(more.all.size() == 8 && more.names == QStringList({"A", "b"}) && more.options == QStringList({"Hat", "bag"}) && wrong.size() == 1,
          "every variant with every choice", double(more.all.size()));
    const MapGlobeFigureVariant &bare = more.all[std::size_t(more.index(0, 3))];
    check(bare.id == "a.no-hat.no-bag" && bare.base == "a" && bare.without == QStringList({"x", "hat", "bag", "strap"}) && more.all[4].id == "b",
          "what is taken off besides");
    check(more.variantOf(6) == 1 && more.offOf(6) == 2, "and back");
    const MapGlobeFigureVariants single = mapGlobeReadFigureVariants(R"({"options": [{"id": "hat", "parts": ["hat"]}]})", wrong);
    check(single.choice() && single.all.size() == 2 && single.all[0].id.isEmpty() && single.all[1].id == ".no-hat", "options alone");

    MapGlobeVehicleAsset asset;
    asset.materials.resize(3);
    asset.materials[0].name = "shirt";
    asset.materials[1].name = asset.materials[2].name = "cloth";
    asset.meshes.resize(1);
    for (const int material : {1, 0, 2, 0})
    {
        asset.meshes[0].append(MapGlobeVehiclePrimitive());
        asset.meshes[0].last().material = material;
    }
    QStringList missing;
    const MapGlobeFigureOutfit outfit = mapGlobeFigureOutfit(asset, list[1], &missing);
    check(outfit.without == std::set<int>({1, 2}) && outfit.colors.size() == 1 && outfit.colors.at(0) == QVector3D(1, 0, 0) && missing.size() == 1,
          "parts by name");
    mapGlobeLeaveOut(asset, outfit.without);
    check(asset.meshes[0].size() == 2 && asset.meshes[0][0].material == 0 && asset.meshes[0][1].material == 0, "left out");

    QImage image(64, 64, QImage::Format_ARGB32);
    image.fill(qRgb(10, 40, 160));
    for (int y = 0; y < 32; ++y)
        for (int x = 0; x < 64; ++x)
            image.setPixel(x, y, qRgba(30, 90, 250, 128));
    const QImage red = mapGlobeRecolored(image, {0.3f, 0.02f, 0.02f});
    check(qRed(red.pixel(5, 5)) > 1.5 * qRed(red.pixel(5, 50)) && qRed(red.pixel(5, 50)) > 3 * qBlue(red.pixel(5, 50))
        && qAlpha(red.pixel(5, 5)) == 128 && std::abs(mapGlobeMeanLuminance(red) - 0.0795f) < 0.01f, "another colour, as light and dark as before",
        double(mapGlobeMeanLuminance(red)));
}
}

int main()
{
    config();
    menu();
    chosen();
    variants();
    idling();
    animator();
    if (failures == 0)
        std::puts("Idling tests passed");
    return failures == 0 ? 0 : 1;
}
