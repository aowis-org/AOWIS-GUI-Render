#include "map/render/map_globe_figure_preview.h"

#include "map/render/map_globe_character.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <vector>

namespace
{
// Large textures shrink first, or the picture would be noise.
constexpr int TextureExtent = 512;

struct Texture
{
    QImage image;
    QRgb at(QVector2D uv) const
    {
        const int width = this->image.width(), height = this->image.height();
        const float u = uv.x() - std::floor(uv.x()), v = uv.y() - std::floor(uv.y());
        return this->image.pixel(std::clamp(int(u * float(width)), 0, width - 1), std::clamp(int(v * float(height)), 0, height - 1));
    }
};
}

QImage mapGlobeFigurePreview(const MapGlobeVehicleAsset &asset, const QSize &size)
{
    if (size.isEmpty() || size.width() > 2048 || size.height() > 2048)
        return {};
    MapGlobeCharacterAnimator animator;
    animator.useStridesOf(asset);
    animator.reset(0.0);
    const std::vector<QMatrix4x4> skin = animator.skinMatrices(asset);
    if (skin.empty())
        return {};
    std::vector<Texture> textures;
    for (const QImage &image : asset.images)
        textures.push_back({image.isNull() ? QImage()
            : (std::max(image.width(), image.height()) > TextureExtent
                ? image.scaled(TextureExtent, TextureExtent, Qt::KeepAspectRatio, Qt::SmoothTransformation) : image)
                  .convertToFormat(QImage::Format_ARGB32)});

    struct Vertex
    {
        QVector3D position;
        QVector3D normal;
        QVector2D uv;
    };
    struct Part
    {
        std::vector<Vertex> vertices;
        const MapGlobeVehiclePrimitive *primitive = nullptr;
        const MapGlobeVehicleMaterial *material = nullptr;
    };
    // Turned a little to the side. Looked at along -Z.
    QMatrix4x4 view;
    view.rotate(-24.0f, 0.0f, 1.0f, 0.0f);
    std::vector<Part> parts;
    constexpr float Far = std::numeric_limits<float>::max();
    QVector2D low(Far, Far), high(-Far, -Far);
    static const MapGlobeVehicleMaterial plain;
    for (const MapGlobeVehicleNode &node : asset.nodes)
    {
        if (node.mesh < 0 || node.mesh >= asset.meshes.size())
            continue;
        for (const MapGlobeVehiclePrimitive &primitive : asset.meshes.at(node.mesh))
        {
            Part part;
            part.primitive = &primitive;
            part.material = primitive.material >= 0 && primitive.material < asset.materials.size()
                ? &asset.materials.at(primitive.material) : &plain;
            if (part.material->alphaMode == QStringLiteral("BLEND") || part.material->eye < 0.0f)
                continue; // shades and gloss on the eyes
            const bool skinned = primitive.joints.size() == std::size_t(primitive.vertices.size());
            for (qsizetype i = 0; i < primitive.vertices.size(); ++i)
            {
                const MapGlobeVehicleVertex &from = primitive.vertices.at(i);
                QVector3D position, normal;
                if (skinned)
                {
                    for (std::size_t k = 0; k < 4; ++k)
                    {
                        const float weight = primitive.weights[std::size_t(i)][k];
                        const std::size_t joint = primitive.joints[std::size_t(i)][k];
                        if (weight <= 0.0f || joint >= skin.size())
                            continue;
                        position += weight * skin[joint].map(from.position);
                        normal += weight * skin[joint].mapVector(from.normal);
                    }
                }
                else
                {
                    position = node.transform.map(from.position);
                    normal = node.transform.mapVector(from.normal);
                }
                const QVector3D seen = view.map(position);
                part.vertices.push_back({seen, view.mapVector(normal).normalized(), from.uv});
                low = {std::min(low.x(), seen.x()), std::min(low.y(), seen.y())};
                high = {std::max(high.x(), seen.x()), std::max(high.y(), seen.y())};
            }
            parts.push_back(std::move(part));
        }
    }
    if (!(high.x() > low.x()) || !(high.y() > low.y()))
        return {};

    // Twice as large and shrunk at the end: smooth edges.
    const int width = 2 * size.width(), height = 2 * size.height();
    const float scale = 0.94f * std::min(float(width) / (high.x() - low.x()), float(height) / (high.y() - low.y()));
    const QVector2D middle = 0.5f * (low + high);
    QImage picture(width, height, QImage::Format_ARGB32);
    picture.fill(Qt::transparent);
    std::vector<float> depth(std::size_t(width) * std::size_t(height), -Far);
    const QVector3D light = QVector3D(-0.45f, 0.65f, 0.75f).normalized();
    for (const Part &part : parts)
    {
        const MapGlobeVehicleMaterial &material = *part.material;
        const Texture *texture = material.baseColorImage >= 0 && std::size_t(material.baseColorImage) < textures.size()
            && !textures[std::size_t(material.baseColorImage)].image.isNull() ? &textures[std::size_t(material.baseColorImage)] : nullptr;
        // The factor is linear light, the pictures are not.
        const std::array<float, 3> factor{std::pow(material.baseColor.x(), 1.0f / 2.2f), std::pow(material.baseColor.y(), 1.0f / 2.2f),
                                          std::pow(material.baseColor.z(), 1.0f / 2.2f)};
        const bool cut = material.alphaMode == QStringLiteral("MASK");
        const QVector<quint32> &indices = part.primitive->indices;
        for (qsizetype i = 0; i + 2 < indices.size(); i += 3)
        {
            std::array<const Vertex *, 3> corner{};
            std::array<QVector2D, 3> at;
            bool valid = true;
            for (std::size_t k = 0; k < 3; ++k)
            {
                const std::size_t index = indices.at(i + qsizetype(k));
                valid = valid && index < part.vertices.size();
                if (!valid)
                    break;
                corner[k] = &part.vertices[index];
                at[k] = {0.5f * float(width) + (corner[k]->position.x() - middle.x()) * scale,
                         0.5f * float(height) - (corner[k]->position.y() - middle.y()) * scale};
            }
            if (!valid)
                continue;
            const float area = (at[1].x() - at[0].x()) * (at[2].y() - at[0].y()) - (at[2].x() - at[0].x()) * (at[1].y() - at[0].y());
            // Both sides, as in the map.
            if (std::abs(area) < 1.0e-6f)
                continue;
            const int left = std::max(0, int(std::floor(std::min({at[0].x(), at[1].x(), at[2].x()}))));
            const int right = std::min(width - 1, int(std::ceil(std::max({at[0].x(), at[1].x(), at[2].x()}))));
            const int top = std::max(0, int(std::floor(std::min({at[0].y(), at[1].y(), at[2].y()}))));
            const int bottom = std::min(height - 1, int(std::ceil(std::max({at[0].y(), at[1].y(), at[2].y()}))));
            for (int y = top; y <= bottom; ++y)
            {
                QRgb *const line = reinterpret_cast<QRgb *>(picture.scanLine(y));
                for (int x = left; x <= right; ++x)
                {
                    const QVector2D p(float(x) + 0.5f, float(y) + 0.5f);
                    const float b = ((p.x() - at[0].x()) * (at[2].y() - at[0].y()) - (at[2].x() - at[0].x()) * (p.y() - at[0].y())) / area;
                    const float c = ((at[1].x() - at[0].x()) * (p.y() - at[0].y()) - (p.x() - at[0].x()) * (at[1].y() - at[0].y())) / area;
                    const float a = 1.0f - b - c;
                    if (a < 0.0f || b < 0.0f || c < 0.0f)
                        continue;
                    const float z = a * corner[0]->position.z() + b * corner[1]->position.z() + c * corner[2]->position.z();
                    float &nearest = depth[std::size_t(y) * std::size_t(width) + std::size_t(x)];
                    if (z <= nearest)
                        continue;
                    const QRgb color = texture ? texture->at(a * corner[0]->uv + b * corner[1]->uv + c * corner[2]->uv) : qRgb(255, 255, 255);
                    if (cut && float(qAlpha(color)) / 255.0f < material.alphaCutoff)
                        continue;
                    nearest = z;
                    QVector3D normal = (a * corner[0]->normal + b * corner[1]->normal + c * corner[2]->normal).normalized();
                    if (normal.z() < 0.0f)
                        normal = -normal;
                    const float shade = 0.52f + 0.62f * std::max(0.0f, QVector3D::dotProduct(normal, light));
                    line[x] = qRgb(std::min(255, int(float(qRed(color)) * factor[0] * shade)),
                                   std::min(255, int(float(qGreen(color)) * factor[1] * shade)),
                                   std::min(255, int(float(qBlue(color)) * factor[2] * shade)));
                }
            }
        }
    }
    return picture.scaled(size, Qt::IgnoreAspectRatio, Qt::SmoothTransformation);
}
