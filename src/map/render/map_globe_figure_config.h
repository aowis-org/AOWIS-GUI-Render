#ifndef MAP_GLOBE_FIGURE_CONFIG_H
#define MAP_GLOBE_FIGURE_CONFIG_H

#include <QByteArray>
#include <QString>
#include <QStringList>

#include <vector>

// What a figure's own clips are for: figure.json next to its GLB. The format is
// described in docs/host-integration.md. Without it a figure does what it always did.
struct MapGlobeFigureConfig
{
    struct Range
    {
        double least = 0.0;
        double most = 0.0;
    };
    struct Choice
    {
        int clip = -1; // index into MapGlobeVehicleAsset::clips
        double weight = 1.0; // how often, compared with the others
    };
    // Standing still: loops in which he rests, one after the other, and now and
    // then a gesture that is played once.
    std::vector<Choice> rests;
    Range rest_s{10.0, 20.0};
    std::vector<Choice> gestures;
    Range gesture_every_s{15.0, 40.0};
    // The player's own figure begins after standing still for so long, 0 never.
    double player_after_s = 10.0;

    // What can be chosen in the menus: the groups of the file, then the gestures and
    // the resting poses. Empty unless the file asks for the menu.
    struct Animation
    {
        int clip = -1;
        QString title;
        bool repeats = false; // until he does something else; otherwise once
    };
    struct AnimationGroup
    {
        QString name;
        std::vector<Animation> animations;
    };
    std::vector<AnimationGroup> animation_groups;

    bool idles() const { return !this->rests.empty() || !this->gestures.empty(); }
};

// `clips` are the names of the figure's clips and how long they take [s]. What cannot
// be used is left out and told in `problems`; the rest counts. `variant`: one of the
// figure's variants (MapGlobeFigureVariant::base), which may have an "idle" of its own.
struct MapGlobeFigureClip
{
    QString name;
    double duration = 0.0;
};
MapGlobeFigureConfig mapGlobeReadFigureConfig(const QByteArray &json, const std::vector<MapGlobeFigureClip> &clips, QStringList &problems,
                                              const QString &variant = {});

#endif // MAP_GLOBE_FIGURE_CONFIG_H
