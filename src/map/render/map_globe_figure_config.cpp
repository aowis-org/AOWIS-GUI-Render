#include "map/render/map_globe_figure_config.h"

#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonObject>

#include <algorithm>
#include <cmath>

namespace
{
// "look_around" as "Look around", without the "rest_" that says what it is for.
QString titleOf(const QString &clip)
{
    QString title = clip.startsWith(QStringLiteral("rest_")) ? clip.mid(5) : clip;
    title = title.replace(QLatin1Char('_'), QLatin1Char(' ')).simplified();
    return title.isEmpty() ? clip : title.left(1).toUpper() + title.mid(1);
}

// What the menus show of a list of clips; each clip once in all groups.
void addAnimations(std::vector<MapGlobeFigureConfig::AnimationGroup> &groups, const QString &name, const QJsonValue &list,
                   const std::vector<MapGlobeFigureClip> &clips, bool repeats, QStringList *problems)
{
    using Group = MapGlobeFigureConfig::AnimationGroup;
    for (const QJsonValue &item : list.toArray())
    {
        const QJsonObject one = item.toObject();
        const QString clip_name = item.isObject() ? one.value(QStringLiteral("name")).toString() : item.toString();
        const std::vector<MapGlobeFigureClip>::const_iterator found = std::find_if(clips.begin(), clips.end(),
            [&clip_name](const MapGlobeFigureClip &clip) { return clip.name == clip_name; });
        if (found == clips.end() || !(found->duration > 0.1))
        {
            if (problems)
                problems->append(QStringLiteral("there is no clip \"%1\"").arg(clip_name));
            continue;
        }
        const int clip = int(found - clips.begin());
        const bool there = std::any_of(groups.begin(), groups.end(), [clip](const Group &group)
        {
            return std::any_of(group.animations.begin(), group.animations.end(),
                [clip](const MapGlobeFigureConfig::Animation &animation) { return animation.clip == clip; });
        });
        if (there)
            continue;
        std::vector<Group>::iterator group = std::find_if(groups.begin(), groups.end(), [&name](const Group &other) { return other.name == name; });
        if (group == groups.end())
            group = groups.insert(groups.end(), Group{name, {}});
        group->animations.push_back({clip, one.value(QStringLiteral("title")).toString(titleOf(clip_name)),
                                     one.value(QStringLiteral("repeat")).toBool(repeats)});
    }
}

// A name, or {"name": ..., "weight": ...}.
std::vector<MapGlobeFigureConfig::Choice> choices(const QJsonValue &list, const std::vector<MapGlobeFigureClip> &clips, QStringList &problems)
{
    std::vector<MapGlobeFigureConfig::Choice> result;
    if (!list.isUndefined() && !list.isArray())
        problems.append(QStringLiteral("\"clips\" is not a list"));
    for (const QJsonValue &item : list.toArray())
    {
        const QString name = item.isObject() ? item.toObject().value(QStringLiteral("name")).toString() : item.toString();
        const double weight = item.toObject().value(QStringLiteral("weight")).toDouble(1.0);
        const std::vector<MapGlobeFigureClip>::const_iterator found = std::find_if(clips.begin(), clips.end(),
            [&name](const MapGlobeFigureClip &clip) { return clip.name == name; });
        if (found == clips.end() || !(found->duration > 0.1))
            problems.append(QStringLiteral("there is no clip \"%1\"").arg(name));
        else if (!(weight >= 0.0) || !std::isfinite(weight))
            problems.append(QStringLiteral("the weight of \"%1\" is not a positive number").arg(name));
        else if (weight > 0.0)
            result.push_back({int(found - clips.begin()), weight});
    }
    return result;
}

void range(const QJsonObject &object, const QString &key, double least, MapGlobeFigureConfig::Range &target, QStringList &problems)
{
    const QJsonValue value = object.value(key);
    if (value.isUndefined())
        return;
    const QJsonArray both = value.toArray();
    const double from = both.size() == 2 ? both.at(0).toDouble(-1.0) : value.toDouble(-1.0);
    const double to = both.size() == 2 ? both.at(1).toDouble(-1.0) : from;
    if (!(from >= 0.0 && to >= from && to <= 86400.0))
    {
        problems.append(QStringLiteral("\"%1\" needs seconds, as [from, to]").arg(key));
        return;
    }
    target = {std::max(least, from), std::max(least, to)};
}
}

MapGlobeFigureConfig mapGlobeReadFigureConfig(const QByteArray &json, const std::vector<MapGlobeFigureClip> &clips, QStringList &problems,
                                              const QString &variant)
{
    MapGlobeFigureConfig result;
    if (json.trimmed().isEmpty())
        return result;
    QJsonParseError error;
    const QJsonDocument document = QJsonDocument::fromJson(json, &error);
    if (!document.isObject())
    {
        problems.append(error.error == QJsonParseError::NoError ? QStringLiteral("it is not an object")
            : QStringLiteral("%1 in line %2").arg(error.errorString()).arg(json.left(error.offset).count('\n') + 1));
        return result;
    }
    const QJsonObject root = document.object();
    if (root.value(QStringLiteral("version")).toInt(1) != 1)
    {
        problems.append(QStringLiteral("only version 1 is known"));
        return result;
    }
    QJsonObject idle = root.value(QStringLiteral("idle")).toObject();
    for (const QJsonValue &one : root.value(QStringLiteral("variants")).toArray())
        if (!variant.isEmpty() && one.toObject().value(QStringLiteral("id")).toString() == variant && one.toObject().contains(QStringLiteral("idle")))
            idle = one.toObject().value(QStringLiteral("idle")).toObject();
    const QJsonObject rest = idle.value(QStringLiteral("rest")).toObject(), gestures = idle.value(QStringLiteral("gestures")).toObject();
    result.rests = choices(rest.value(QStringLiteral("clips")), clips, problems);
    range(rest, QStringLiteral("changeAfterS"), 2.0, result.rest_s, problems);
    result.gestures = choices(gestures.value(QStringLiteral("clips")), clips, problems);
    range(gestures, QStringLiteral("everyS"), 0.5, result.gesture_every_s, problems);
    const QJsonValue after = idle.value(QStringLiteral("playerAfterS"));
    if (!after.isUndefined())
    {
        const double seconds = after.toDouble(-1.0);
        if (seconds >= 0.0)
            result.player_after_s = seconds;
        else
            problems.append(QStringLiteral("\"playerAfterS\" needs seconds, 0 for never"));
    }
    const QJsonObject menu = root.value(QStringLiteral("animations")).toObject();
    if (menu.value(QStringLiteral("menu")).toBool(false))
    {
        for (const QJsonValue &group : menu.value(QStringLiteral("groups")).toArray())
        {
            const QString name = group.toObject().value(QStringLiteral("name")).toString();
            if (name.isEmpty())
                problems.append(QStringLiteral("a group of animations needs a \"name\""));
            else
                addAnimations(result.animation_groups, name, group.toObject().value(QStringLiteral("clips")), clips, true, &problems);
        }
        addAnimations(result.animation_groups, QStringLiteral("Gestures"), gestures.value(QStringLiteral("clips")), clips, false, nullptr);
        addAnimations(result.animation_groups, QStringLiteral("Poses"), rest.value(QStringLiteral("clips")), clips, true, nullptr);
    }
    return result;
}
