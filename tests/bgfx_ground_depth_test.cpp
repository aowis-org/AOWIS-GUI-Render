#include "map/bgfx/map_bgfx_ground_depth.h"
#include "map/bgfx/map_bgfx_hud_canvas.h"

#include <QMatrix4x4>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <functional>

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
}

int main()
{
    // 1.7 m above level ground (z up), looking north.
    const QVector3D eye(3.0f, -2.0f, 1.7f);
    QMatrix4x4 camera;
    camera.perspective(60.0f, 800.0f / 600.0f, 0.1f, 50000.0f);
    camera.lookAt(eye, eye + QVector3D(0.0f, 1.0f, -0.05f), QVector3D(0.0f, 0.0f, 1.0f));
    std::array<float, 16> matrix;
    std::copy_n(camera.constData(), matrix.size(), matrix.begin());
    const MapBgfxGroundDepth depth(matrix, {eye.x(), eye.y(), eye.z()}, 800.0, 600.0, false);
    const MapBgfxGroundDepth from_zero(matrix, {eye.x(), eye.y(), eye.z()}, 800.0, 600.0, true);
    const std::function<QVector3D(const QVector3D &)> screen = [&camera](const QVector3D &point)
    {
        const QVector3D ndc = camera.map(point);
        return QVector3D((ndc.x() + 1.0f) * 400.0f, (1.0f - ndc.y()) * 300.0f, ndc.z());
    };
    for (const float distance : {6.0f, 40.0f, 900.0f})
    {
        const QVector3D place(4.0f, eye.y() + distance, 0.0f);
        const QVector3D at = screen(place);
        const float mark = depth.at({place.x(), place.y(), 0.0}, {0.0, 0.0, 1.0}, at.x(), at.y());
        // In front of the ground it lies on, behind what stands well in front.
        check(mark < at.z(), "not swallowed by the ground");
        const QVector3D before = screen(eye + (place - eye) * 0.9f);
        check(mark > before.z(), "hidden by what is in front");
        check(std::abs(from_zero.at({place.x(), place.y(), 0.0}, {0.0, 0.0, 1.0}, at.x(), at.y()) - (0.5f * mark + 0.5f)) < 1e-5f,
              "depth from zero");
        // The lower part of an arrow lies on nearer ground.
        const float lower = depth.at({place.x(), place.y(), 0.0}, {0.0, 0.0, 1.0}, at.x(), at.y() + 6.0);
        const float upper = depth.at({place.x(), place.y(), 0.0}, {0.0, 0.0, 1.0}, at.x(), at.y() - 6.0);
        check(lower < mark && std::abs(upper - mark) < 1e-3f, "lies flat");
    }
    check(MapBgfxGroundDepth::nearerShare(10.0, 0.15) < 0.1 && MapBgfxGroundDepth::nearerShare(1000.0, 1.0) < 0.01, "a small share");

    MapBgfxHudCanvas canvas;
    canvas.fillTriangle({0, 0}, {1, 0}, {0, 1}, 0xffffffff);
    canvas.beginGroundMark(8.0, 50.0);
    canvas.fillTriangle({0, 0}, {1, 0}, {0, 1}, 0xffffffff);
    canvas.beginGroundMark(8.1, 50.1);
    canvas.fillTriangle({0, 0}, {1, 0}, {0, 1}, 0xffffffff);
    canvas.endGroundMark();
    canvas.fillTriangle({0, 0}, {1, 0}, {0, 1}, 0xffffffff);
    const QVector<MapBgfxHudCanvas::GroundMark> &marks = canvas.groundMarks();
    check(marks.size() == 2 && marks[0].first_index > 0 && marks[0].end_index == marks[1].first_index
              && marks[1].end_index < canvas.indices().size() && marks[1].end_vertex > marks[1].first_vertex,
          "ground marks of the canvas");
    canvas.clear();
    check(canvas.groundMarks().isEmpty(), "cleared");
    if (failures == 0)
        std::puts("Ground depth: ok");
    return failures == 0 ? 0 : 1;
}
