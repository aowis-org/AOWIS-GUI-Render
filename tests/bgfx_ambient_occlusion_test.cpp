#include "map/bgfx/map_bgfx_ambient_occlusion_camera.h"

#include <QVector3D>
#include <QVector4D>

#include <algorithm>
#include <cmath>
#include <cstdio>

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
}

int main()
{
    const QVector3D forward = QVector3D(0.3f, 0.8f, -0.2f).normalized();
    const QVector3D up = QVector3D(0.1f, 0.2f, 0.95f).normalized();
    QMatrix4x4 projection;
    projection.perspective(50.0f, 16.0f / 9.0f, 0.1f, 60000.0f);
    QMatrix4x4 from_eye = projection;
    from_eye.lookAt(QVector3D(), forward, up);
    const MapBgfxAmbientOcclusionCamera camera = MapBgfxAmbientOcclusionCamera::make(from_eye, 70.0);
    check(camera.valid(), "a perspective camera is usable");
    check(near(camera.tangent_y, std::tan(25.0 * 3.14159265358979 / 180.0), 1e-5)
              && near(camera.tangent_x, camera.tangent_y * 16.0 / 9.0, 1e-5), "field of view");
    check(near(camera.near_m, 0.1, 1e-4), "near plane");

    // Seen from an origin somewhere else, as terrain (render origin) and models are.
    const QVector3D eye(420.0f, -310.0f, 95.0f);
    QMatrix4x4 from_origin = from_eye;
    from_origin.translate(-eye);
    const QVector3D right = QVector3D::crossProduct(forward, up).normalized();
    for (const bool from_zero : {false, true})
    {
        const QMatrix4x4 depth_pass = camera.depthMatrix(from_origin, from_zero);
        for (const double distance : {0.5, 3.0, 20.0, 60.0})
        {
            const QVector3D point = eye + forward * float(distance) + right * float(0.2 * distance);
            const QVector4D scene = from_origin * QVector4D(point, 1.0f);
            const QVector4D clip = depth_pass * QVector4D(point, 1.0f);
            check(clip.x() == scene.x() && clip.y() == scene.y() && clip.w() == scene.w(),
                  "the depth pass shows the same picture");
            const double raw = double(clip.z()) / double(clip.w());
            const double depth = from_zero ? raw : 0.5 * (raw + 1.0);
            const double back = camera.near_m * camera.far_m
                / (camera.far_m - depth * (camera.far_m - camera.near_m));
            check(near(back, distance, 0.01 * distance), "the distance comes back from the depth");
            const QVector4D exact = from_eye * QVector4D(point - eye, 1.0f);
            check(near(camera.scene_constant + camera.scene_slope / distance,
                       0.5 * (double(exact.z()) / double(exact.w()) + 1.0), 1e-5),
                  "the depth of the map view at a distance");
        }
        const QVector4D beyond = depth_pass * QVector4D(eye + forward * 80.0f, 1.0f);
        check(beyond.z() > beyond.w(), "nothing beyond the far plane");
    }
    check(!MapBgfxAmbientOcclusionCamera::make(from_eye, 0.05).valid(), "far plane before the near one");
    if (failures == 0)
        std::puts("ambient occlusion camera ok");
    return failures == 0 ? 0 : 1;
}
