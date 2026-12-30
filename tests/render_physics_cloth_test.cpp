#include "physics/cloth.h"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <functional>
#include <memory>
#include <numbers>
#include <stdexcept>

// A plain skirt on a hip with two legs.
namespace
{
using aowis::physics::Cloth;
using aowis::physics::Vector;
int failures = 0;
void check(bool ok, const char *what)
{
    if (ok)
        return;
    std::fprintf(stderr, "FAIL: %s\n", what);
    ++failures;
}
constexpr int Around = 48;
constexpr int Rows = 13;
constexpr double LegRadius = 0.08;

struct Skirt
{
    std::vector<Cloth::Vertex> vertices;
    std::vector<std::uint32_t> triangles;
    std::vector<Cloth::Capsule> legs;
};
Skirt skirt()
{
    Skirt result;
    for (int row = 0; row < Rows; ++row)
        for (int k = 0; k <= Around; ++k) // the seam has its vertices twice
        {
            const double t = double(row) / (Rows - 1), a = 2 * std::numbers::pi * (k % Around) / Around;
            const double radius = 0.16 + 0.28 * t;
            Cloth::Vertex vertex;
            vertex.position = {float(radius * std::sin(a)), float(1.0 - 0.9 * t), float(radius * std::cos(a))};
            vertex.weights = {1, 0, 0, 0};
            vertex.freedom = row == 0 ? 0.0f : float(0.05 + 0.8 * t);
            result.vertices.push_back(vertex);
        }
    for (int row = 0; row + 1 < Rows; ++row)
        for (int k = 0; k < Around; ++k)
        {
            const std::uint32_t q = std::uint32_t(row * (Around + 1) + k);
            for (std::uint32_t i : {q, q + 1, q + Around + 1, q + 1, q + Around + 2, q + Around + 1})
                result.triangles.push_back(i);
        }
    result.legs = {{1, {0.09, 0.95, 0}, {0.09, 0.1, 0}, LegRadius}, {2, {-0.09, 0.95, 0}, {-0.09, 0.1, 0}, LegRadius}};
    return result;
}
// Legs swing about the hip; everything turned by a heading.
std::array<Cloth::Transform, 3> pose(double swing, double heading = 0.0)
{
    const float c = float(std::cos(heading)), s = float(std::sin(heading));
    std::array<Cloth::Transform, 3> result;
    for (int joint = 0; joint < 3; ++joint)
    {
        const double angle = joint == 0 ? 0.0 : joint == 1 ? swing : -swing;
        const float ca = float(std::cos(angle)), sa = float(std::sin(angle));
        // Turn about x through (0, 0.95, 0), then about y.
        const std::array<std::array<float, 4>, 3> m{{{1, 0, 0, 0}, {0, ca, -sa, 0.95f - 0.95f * ca}, {0, sa, ca, -0.95f * sa}}};
        for (std::size_t k = 0; k < 4; ++k)
            result[std::size_t(joint)][k] = c * m[0][k] + s * m[2][k];
        for (std::size_t k = 0; k < 4; ++k)
            result[std::size_t(joint)][4 + k] = m[1][k];
        for (std::size_t k = 0; k < 4; ++k)
            result[std::size_t(joint)][8 + k] = c * m[2][k] - s * m[0][k];
    }
    return result;
}
Vector moved(const Cloth::Transform &m, Vector p)
{
    return {m[0] * p.x + m[1] * p.y + m[2] * p.z + m[3], m[4] * p.x + m[5] * p.y + m[6] * p.z + m[7],
            m[8] * p.x + m[9] * p.y + m[10] * p.z + m[11]};
}
// How deep the deepest vertex is inside a leg.
double depth(const std::vector<Cloth::Point> &places, const Skirt &model, const std::array<Cloth::Transform, 3> &now)
{
    double deepest = 0.0;
    for (const Cloth::Capsule &leg : model.legs)
    {
        const Vector a = moved(now[leg.joint], leg.from), b = moved(now[leg.joint], leg.to);
        const Vector d{b.x - a.x, b.y - a.y, b.z - a.z};
        for (const Cloth::Point &p : places)
        {
            const Vector q{p[0] - a.x, p[1] - a.y, p[2] - a.z};
            const double t = std::clamp((q.x * d.x + q.y * d.y + q.z * d.z) / (d.x * d.x + d.y * d.y + d.z * d.z), 0.0, 1.0);
            deepest = std::max(deepest, LegRadius - std::hypot(q.x - t * d.x, q.y - t * d.y, q.z - t * d.z));
        }
    }
    return deepest;
}
double hem(const std::vector<Cloth::Point> &places, std::size_t axis)
{
    double sum = 0.0;
    for (int k = 0; k < Around; ++k)
        sum += places[std::size_t((Rows - 1) * (Around + 1) + k)][axis] / Around;
    return sum;
}
}

int main()
{
    const Skirt model = skirt();
    Cloth cloth(model.vertices, model.triangles, model.legs, 3);
    std::vector<Cloth::Point> places;
    Cloth::Motion motion;
    motion.restart = true;
    check(cloth.advance(1.0 / 60, pose(0), motion), "starts");
    motion.restart = false;
    for (int i = 0; i < 180; ++i)
        cloth.advance(1.0 / 60, pose(0), motion);
    cloth.positions(places);
    check(places.size() == model.vertices.size(), "every vertex comes back");
    double seam = 0.0, sewn = 0.0, lowest = 1.0, width = 0.0;
    for (int row = 0; row < Rows; ++row)
        for (std::size_t k = 0; k < 3; ++k)
            seam = std::max(seam, double(std::abs(places[std::size_t(row * (Around + 1))][k] - places[std::size_t(row * (Around + 1) + Around)][k])));
    for (int k = 0; k <= Around; ++k)
        for (std::size_t c = 0; c < 3; ++c)
            sewn = std::max(sewn, double(std::abs(places[std::size_t(k)][c] - model.vertices[std::size_t(k)].position[c])));
    for (const Cloth::Point &p : places)
    {
        lowest = std::min(lowest, double(p[1]));
        width = std::max(width, double(std::hypot(p[0], p[2])));
    }
    check(seam == 0.0 && sewn < 1e-4, "seam closed, waist sewn on");
    check(lowest > -0.005 && width > 0.30 && width < 0.60, "hangs wide and above the ground");
    check(std::abs(hem(places, 0)) < 0.03 && std::abs(hem(places, 2)) < 0.03, "hangs straight down");

    // Running north (+z): the skirt trails, the legs stay inside.
    motion.velocity = {0, 0, 7};
    for (int i = 0; i < 240; ++i)
        cloth.advance(1.0 / 60, pose(0), motion);
    cloth.positions(places);
    const double trailing = hem(places, 2);
    double deepest = 0.0, slowest = 0.0, total = 0.0;
    constexpr int Frames = 600;
    for (int i = 0; i < Frames; ++i)
    {
        const std::array<Cloth::Transform, 3> now = pose(0.75 * std::sin(2 * std::numbers::pi * 1.9 * i / 60.0));
        const std::chrono::steady_clock::time_point start = std::chrono::steady_clock::now();
        cloth.advance(1.0 / 60, now, motion);
        const double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start).count();
        slowest = std::max(slowest, ms);
        total += ms;
        cloth.positions(places);
        if (i > 60)
            deepest = std::max(deepest, depth(places, model, now));
    }
    std::printf("running: %.1f mm into a leg at most, hem trails %.2f m, %.2f ms per step (worst %.2f)\n",
                deepest * 1000, -trailing, total / Frames, slowest);
    check(deepest < 0.03, "legs stay inside");
    check(trailing < -0.03 && trailing > -0.5, "trails behind");
    // Uneven frames and a sudden stop.
    motion.velocity = {};
    for (int i = 0; i < 200; ++i)
        check(cloth.advance(i % 3 ? 1.0 / 144 : 1.0 / 20, pose(0, 0.02 * i), motion), "uneven frames");
    cloth.positions(places);
    for (const Cloth::Point &p : places)
        if (!(std::hypot(p[0], p[2]) < 0.9 && p[1] > -0.02 && p[1] < 1.05))
        {
            check(false, "settles after stopping and turning");
            break;
        }
    // The same skirt, limp: it sinks towards the legs instead of standing out.
    {
        Skirt limp = model;
        for (Cloth::Vertex &vertex : limp.vertices)
            vertex.softness = 1.0f;
        std::array<double, 2> stands{};
        for (std::size_t which = 0; which < 2; ++which)
        {
            Cloth garment(which == 0 ? model.vertices : limp.vertices, model.triangles, model.legs, 3);
            Cloth::Motion rest;
            rest.restart = true;
            garment.advance(1.0 / 60, pose(0), rest);
            rest.restart = false;
            for (int i = 0; i < 300; ++i)
                garment.advance(1.0 / 60, pose(0), rest);
            garment.positions(places);
            for (int k = 0; k < Around; ++k)
            {
                const Cloth::Point &p = places[std::size_t((Rows - 1) * (Around + 1) + k)];
                stands[which] += std::hypot(p[0], p[2]) / Around;
            }
        }
        std::printf("hem stands out %.3f m, limp %.3f m\n", stands[0], stands[1]);
        check(stands[1] < stands[0] - 0.02, "soft parts hang limp");
        limp.vertices[0].softness = 1.5f;
        bool refused = false;
        try
        {
            Cloth wrong(limp.vertices, limp.triangles, limp.legs, 3);
        }
        catch (const std::invalid_argument &)
        {
            refused = true;
        }
        check(refused, "softness above 1 is refused");
    }
    // Unusable input changes nothing.
    std::array<Cloth::Transform, 3> broken = pose(0);
    broken[1][5] = std::nanf("");
    check(!cloth.advance(0.01, broken, motion) && !cloth.advance(-1, pose(0), motion)
        && !cloth.advance(0.01, std::span<const Cloth::Transform>(broken.data(), 2), motion), "refuses broken poses");
    const std::function<bool(const Skirt &)> refused = [](const Skirt &bad) {
        try
        {
            const Cloth unusable(bad.vertices, bad.triangles, bad.legs, 3);
        }
        catch (const std::invalid_argument &)
        {
            return true;
        }
        return false;
    };
    Skirt bad = model;
    bad.triangles[4] = 100000;
    check(refused(bad), "refuses unknown vertices");
    bad = model;
    bad.legs[0].radius = -1;
    check(refused(bad), "refuses broken colliders");
    // Hair: two locks behind a head-sized ball, roots fixed.
    std::vector<Cloth::Vertex> locks;
    const std::vector<std::uint32_t> lengths{10, 12};
    for (std::uint32_t length : lengths)
        for (std::uint32_t i = 0; i < length; ++i)
        {
            Cloth::Vertex vertex;
            vertex.position = {length == 10 ? -0.05f : 0.05f, 1.6f - 0.05f * float(i), -0.13f};
            vertex.weights = {1, 0, 0, 0};
            vertex.freedom = i == 0 ? 0.0f : 0.05f * float(i);
            locks.push_back(vertex);
        }
    const std::vector<Cloth::Capsule> head{{0, {-0.03, 1.55, 0}, {0.03, 1.55, 0}, 0.1}};
    Cloth::Material strands;
    strands.shape_rate = 45.0f;
    strands.petticoat_rate = 0.0f;
    strands.bend_compliance = 1.0e-5f;
    strands.mass_kg = 0.3;
    const std::unique_ptr<Cloth> hair = Cloth::hair(locks, lengths, head, 3, strands);
    motion.restart = true;
    hair->advance(1.0 / 60, pose(0), motion);
    motion.restart = false;
    // Backwards, so that the air pushes the hair onto the head.
    motion.velocity = {0, 0, -7};
    for (int i = 0; i < 240; ++i)
        check(hair->advance(1.0 / 60, pose(0), motion), "hair moves");
    hair->positions(places);
    check(places.size() == locks.size() && std::abs(places[0][1] - 1.6f) < 1e-4f && std::abs(places[10][1] - 1.6f) < 1e-4f, "roots stay");
    double longest = 0.0, inside = 1.0;
    for (std::size_t i = 0; i < places.size(); ++i)
    {
        inside = std::min(inside, double(std::hypot(std::max(0.0f, std::abs(places[i][0]) - 0.03f), places[i][1] - 1.55f, places[i][2])));
        if (i + 1 < places.size() && i != 9)
            longest = std::max(longest, double(std::hypot(places[i + 1][0] - places[i][0], places[i + 1][1] - places[i][1], places[i + 1][2] - places[i][2])));
    }
    check(longest < 0.053 && inside > 0.095, "hair keeps its length and off the head");
    check(places.back()[2] > -0.11f, "hair flies with the air");
    const std::vector<std::uint32_t> wrong{10, 11};
    try
    {
        Cloth::hair(locks, wrong, head, 3, strands);
        check(false, "refuses wrong lengths");
    }
    catch (const std::invalid_argument &)
    {
    }
    if (failures == 0)
        std::puts("Cloth tests passed");
    return failures == 0 ? 0 : 1;
}
