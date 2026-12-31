#ifndef MAP_BGFX_AMBIENT_OCCLUSION_CAMERA_H
#define MAP_BGFX_AMBIENT_OCCLUSION_CAMERA_H

#include <QMatrix4x4>

#include <array>
#include <cmath>

// The map camera for the depth pass of the ambient occlusion: the same picture,
// but ending at a few dozen metres, and what its shaders need to know about
// either depth. Matrices are OpenGL's (depth -1..1), as MapGlobeCamera's.
struct MapBgfxAmbientOcclusionCamera
{
    double tangent_x = 0.0; // of half the field of view
    double tangent_y = 0.0;
    double near_m = 0.0;
    double far_m = 0.0;
    // Depth 0..1 of the map view at a distance: constant + slope / distance.
    double scene_constant = 0.0;
    double scene_slope = 0.0;

    bool valid() const
    {
        return std::isfinite(this->tangent_x) && std::isfinite(this->tangent_y) && this->tangent_x > 0.0
            && this->tangent_y > 0.0 && std::isfinite(this->near_m) && this->near_m > 0.0
            && this->far_m > this->near_m;
    }

    // from_eye: clip from positions relative to the eye. There the matrix has
    // no large translation that could hide its planes.
    static MapBgfxAmbientOcclusionCamera make(const QMatrix4x4 &from_eye, double far_m)
    {
        MapBgfxAmbientOcclusionCamera result;
        const double wx = from_eye(3, 0), wy = from_eye(3, 1), wz = from_eye(3, 2);
        const double constant = (from_eye(2, 0) * wx + from_eye(2, 1) * wy + from_eye(2, 2) * wz)
            / (wx * wx + wy * wy + wz * wz);
        const double slope = from_eye(2, 3) - constant * from_eye(3, 3);
        result.tangent_x = 1.0 / std::hypot(from_eye(0, 0), from_eye(0, 1), from_eye(0, 2));
        result.tangent_y = 1.0 / std::hypot(from_eye(1, 0), from_eye(1, 1), from_eye(1, 2));
        result.near_m = -slope / (constant + 1.0);
        result.far_m = far_m;
        result.scene_constant = 0.5 * (constant + 1.0);
        result.scene_slope = 0.5 * slope;
        return result;
    }

    // The same clip matrix (from any origin) with this camera's planes.
    // from_zero: the device's clip depth is 0..w (Direct3D, Vulkan, Metal).
    QMatrix4x4 depthMatrix(QMatrix4x4 clip, bool from_zero) const
    {
        const double range = this->far_m - this->near_m;
        double constant = this->far_m / range;
        double slope = -this->far_m * this->near_m / range;
        if (!from_zero)
        {
            constant = 2.0 * constant - 1.0;
            slope *= 2.0;
        }
        for (int column = 0; column < 4; ++column)
            clip(2, column) = float(constant * double(clip(3, column)) + (column == 3 ? slope : 0.0));
        return clip;
    }
};

#endif // MAP_BGFX_AMBIENT_OCCLUSION_CAMERA_H
