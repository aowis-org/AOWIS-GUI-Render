#pragma once

#include <algorithm>

// Shared shape of the existing pipe flow chevron. Both the retained Globe
// network and non-network map overlays use the same two strokes; there is
// no shaft or independent arrowhead geometry. The 2D flow fragment shader
// uses the identical 0.5/0.4 endpoints in local pixel coordinates.
namespace MapFlowChevron
{
constexpr int DefaultLengthPixels = 10;
constexpr double HalfWidthRatio = 0.4;
constexpr double StrokeWidthRatio = 0.2;

inline double strokeWidthPixels(double length_px)
{
    return std::max(1.0, length_px * StrokeWidthRatio);
}

template<class Vector>
struct Shape
{
    Vector tip, tail_first, tail_second;
};

// The caller supplies its local tangent and perpendicular unit vectors.
// Scalar is float for retained globe vertices, qreal/double for HUD points.
template<class Vector, class Scalar>
Shape<Vector> shape(const Vector &center, const Vector &direction,
                    const Vector &normal, Scalar length, Scalar orientation = Scalar(1))
{
    const Vector tip = center + direction * Scalar(orientation * length / 2);
    const Vector base = center - direction * Scalar(orientation * length / 2);
    const Scalar half_width = Scalar(length * HalfWidthRatio);
    return {tip, base + normal * half_width, base - normal * half_width};
}
}
