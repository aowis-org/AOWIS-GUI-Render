#ifndef MAP_GLOBE_CHARACTER_LIMBS_H
#define MAP_GLOBE_CHARACTER_LIMBS_H

#include <QQuaternion>
#include <QVector3D>

#include <algorithm>
#include <cmath>

// Directions and two-bone arms and legs for posing figures.
namespace MapGlobeCharacterLimbs
{
// The part of v across the direction, unit length.
inline QVector3D across(const QVector3D &v, const QVector3D &direction)
{
    const QVector3D d = direction.normalized();
    const QVector3D rest = v - d * QVector3D::dotProduct(v, d);
    return rest.lengthSquared() > 1.0e-8f ? rest.normalized()
        : QVector3D::crossProduct(d, std::abs(d.x()) < 0.8f ? QVector3D(1, 0, 0) : QVector3D(0, 1, 0)).normalized();
}

// Turns direction a with its side vector as into b with bs.
inline QQuaternion aligning(const QVector3D &a, const QVector3D &as, const QVector3D &b, const QVector3D &bs)
{
    const QVector3D ax = a.normalized(), ay = across(as, a), az = QVector3D::crossProduct(ax, ay);
    const QVector3D bx = b.normalized(), by = across(bs, b), bz = QVector3D::crossProduct(bx, by);
    return QQuaternion::fromAxes(bx, by, bz) * QQuaternion::fromAxes(ax, ay, az).conjugated();
}

// Middle joint of an arm or leg between its ends, bending towards pole. The
// end moves closer if it is out of reach.
inline QVector3D bend(const QVector3D &from, QVector3D &to, float upper, float lower, const QVector3D &pole)
{
    const QVector3D line = to - from;
    const float longest = (upper + lower) * 0.995f;
    const float shortest = std::abs(upper - lower) + 0.02f;
    const float length = std::clamp(line.length(), shortest, longest);
    const QVector3D d = line.lengthSquared() > 1.0e-8f ? line.normalized() : QVector3D(0, -1, 0);
    to = from + d * length;
    const float along = (upper * upper - lower * lower + length * length) / (2.0f * length);
    return from + d * along + across(pole, d) * std::sqrt(std::max(0.0f, upper * upper - along * along));
}
}

#endif // MAP_GLOBE_CHARACTER_LIMBS_H
