#include "map/render/map_globe_figure_contact.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <numbers>
#include <unordered_set>

namespace
{
constexpr float SpacingM = 0.02f;
constexpr float CellM = 0.03f;
// Between two neighbouring places the surface may bulge a little.
constexpr double GapM = 0.02;
constexpr float HalfWidthM = 2.4f;
constexpr float LowestM = -1.5f;
constexpr float HighestM = 3.5f;
constexpr int Across = int(2.0f * HalfWidthM / CellM);
constexpr int Up = int((HighestM - LowestM) / CellM);

// Cell of a wall square to the direction, or -1.
int cellOf(float across, float up)
{
    const int column = int(std::floor((across + HalfWidthM) / CellM));
    const int row = int(std::floor((up - LowestM) / CellM));
    return column >= 0 && column < Across && row >= 0 && row < Up ? row * Across + column : -1;
}
}

void MapGlobeFigureSurface::build(const MapGlobeVehicleAsset &asset)
{
    this->samples.clear();
    this->loose_count = this->body_count = 0;
    std::unordered_set<quint64> taken;
    for (const MapGlobeVehicleNode &node : asset.nodes)
    {
        if (node.mesh < 0 || node.mesh >= asset.meshes.size())
            continue;
        for (const MapGlobeVehiclePrimitive &primitive : asset.meshes.at(node.mesh))
        {
            // Counted as MapGlobeCharacterCloth::build() does.
            const bool loose = !primitive.clothFreedom.empty() || !primitive.fibrePoint.empty();
            const std::size_t first = this->loose_count;
            if (loose)
                this->loose_count += primitive.clothFreedom.size() + primitive.fibrePoint.size();
            if (primitive.joints.empty())
                continue;
            for (qsizetype i = 0; i + 2 < primitive.indices.size(); i += 3)
            {
                const std::array<quint32, 3> corner{primitive.indices.at(i), primitive.indices.at(i + 1), primitive.indices.at(i + 2)};
                const QVector3D a = primitive.vertices.at(corner[0]).position;
                const QVector3D ab = primitive.vertices.at(corner[1]).position - a;
                const QVector3D ac = primitive.vertices.at(corner[2]).position - a;
                const float longest = std::max({ab.length(), ac.length(), (ac - ab).length()});
                const int parts = std::clamp(int(std::ceil(longest / SpacingM)), 1, 24);
                for (int u = 0; u <= parts; ++u)
                    for (int v = 0; u + v <= parts; ++v)
                    {
                        const float s = float(u) / float(parts), t = float(v) / float(parts);
                        const QVector3D place = a + ab * s + ac * t;
                        const quint64 key = (quint64(qint64(std::floor(place.x() / SpacingM)) + 0x80000) << 40)
                            | (quint64(qint64(std::floor(place.y() / SpacingM)) + 0x80000) << 20)
                            | quint64(qint64(std::floor(place.z() / SpacingM)) + 0x80000);
                        if (!taken.insert(key).second)
                            continue;
                        const float r = 1.0f - s - t;
                        const quint32 nearest = corner[r >= s && r >= t ? 0 : s >= t ? 1 : 2];
                        this->samples.push_back({place, primitive.joints[nearest], primitive.weights[nearest],
                                                 loose ? int(first + nearest) : -1});
                    }
            }
        }
    }
    const std::vector<Sample>::iterator loose = std::stable_partition(this->samples.begin(), this->samples.end(),
        [](const Sample &sample) { return sample.loose < 0; });
    this->body_count = std::size_t(loose - this->samples.begin());
}

std::vector<QVector3D> MapGlobeFigureSurface::places(std::span<const QMatrix4x4> skin,
                                                     std::span<const MapGlobeCharacterCloth::Vertex> loose, double heading_deg) const
{
    const bool simulated = !loose.empty() && loose.size() == this->loose_count;
    const double heading = heading_deg * std::numbers::pi / 180.0;
    const float c = float(std::cos(heading)), s = float(std::sin(heading));
    std::vector<QVector3D> result;
    result.reserve(this->samples.size());
    for (const Sample &sample : this->samples)
    {
        QVector3D place;
        if (simulated && sample.loose >= 0)
            place = loose[std::size_t(sample.loose)].position;
        else
            for (std::size_t k = 0; k < 4; ++k)
                if (sample.weights[k] > 0.0f && sample.joints[k] < skin.size())
                    place += skin[sample.joints[k]].map(sample.position) * sample.weights[k];
        // The model's axes: right, up, forwards.
        result.emplace_back(c * place.x() + s * place.z(), c * place.z() - s * place.x(), place.y());
    }
    return result;
}

double mapGlobeFigureContactM(std::span<const QVector3D> first, std::span<const QVector3D> second,
                              const QVector2D &direction, double higher_m)
{
    // Seen along the direction, how far the first reaches in every cell of a wall.
    constexpr float Nothing = std::numeric_limits<float>::lowest();
    std::vector<float> reach(std::size_t(Across * Up), Nothing);
    const float e = direction.x(), n = direction.y();
    for (const QVector3D &place : first)
        if (const int cell = cellOf(place.x() * n - place.y() * e, place.z()); cell >= 0)
            reach[std::size_t(cell)] = std::max(reach[std::size_t(cell)], place.x() * e + place.y() * n);
    float contact = Nothing;
    for (const QVector3D &place : second)
        if (const int cell = cellOf(place.x() * n - place.y() * e, place.z() + float(higher_m));
            cell >= 0 && reach[std::size_t(cell)] > Nothing)
            contact = std::max(contact, reach[std::size_t(cell)] - (place.x() * e + place.y() * n));
    return contact > Nothing ? std::max(0.0, double(contact) + GapM) : 0.0;
}

std::optional<double> mapGlobeAimAboveGround(const std::function<std::optional<double>(double)> &clearance,
                                             double aim_m, double farthest_m)
{
    const std::optional<double> start = clearance(0.0);
    if (!start || !(*start > 0.0) || !(farthest_m > 0.0))
        return std::nullopt;
    const double aim = std::min(aim_m, 0.55 * *start);
    double way = 0.0;
    while (way < farthest_m)
    {
        const double before = way;
        way = std::min(farthest_m, before + 0.3 + 0.05 * before);
        const std::optional<double> above = clearance(way);
        if (!above)
            return std::nullopt;
        if (*above > aim)
            continue;
        double over = before, under = way;
        for (int i = 0; i < 12; ++i)
        {
            const double middle = 0.5 * (over + under);
            const std::optional<double> there = clearance(middle);
            (there && *there <= aim ? under : over) = middle;
        }
        return under;
    }
    return std::nullopt;
}

QVector3D mapGlobeCarriedWind(const QVector3D &before, const QVector3D &speed, double most_mps, double seconds)
{
    constexpr double GraduallyS = 0.14;
    if (!(seconds > 0.0) || !(most_mps > 0.0))
        return before;
    const double fast = double(speed.length());
    const QVector3D felt = std::isfinite(fast) && fast > 1.0e-6 ? speed * float(most_mps * std::tanh(fast / most_mps) / fast) : QVector3D();
    return before + (felt - before) * float(1.0 - std::exp(-seconds / GraduallyS));
}
