#include "physics/cloth.h"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <functional>
#include <memory>
#include <numbers>
#include <stdexcept>

// A loose tube of cloth, fixed at the top, around two swinging poles.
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
constexpr double PoleRadius = 0.08;

struct Tube
{
    std::vector<Cloth::Vertex> vertices;
    std::vector<std::uint32_t> triangles;
    std::vector<Cloth::Capsule> poles;
};
Tube tube()
{
    Tube result;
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
    result.poles = {{1, {0.09, 0.95, 0}, {0.09, 0.1, 0}, PoleRadius}, {2, {-0.09, 0.95, 0}, {-0.09, 0.1, 0}, PoleRadius}};
    return result;
}
// Poles swing about the top; everything turned by a heading.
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
// How deep the deepest vertex is inside a pole.
double depth(const std::vector<Cloth::Point> &places, const Tube &model, const std::array<Cloth::Transform, 3> &now)
{
    double deepest = 0.0;
    for (const Cloth::Capsule &pole : model.poles)
    {
        const Vector a = moved(now[pole.joint], pole.from), b = moved(now[pole.joint], pole.to);
        const Vector d{b.x - a.x, b.y - a.y, b.z - a.z};
        for (const Cloth::Point &p : places)
        {
            const Vector q{p[0] - a.x, p[1] - a.y, p[2] - a.z};
            const double t = std::clamp((q.x * d.x + q.y * d.y + q.z * d.z) / (d.x * d.x + d.y * d.y + d.z * d.z), 0.0, 1.0);
            deepest = std::max(deepest, PoleRadius - std::hypot(q.x - t * d.x, q.y - t * d.y, q.z - t * d.z));
        }
    }
    return deepest;
}
double edge(const std::vector<Cloth::Point> &places, std::size_t axis)
{
    double sum = 0.0;
    for (int k = 0; k < Around; ++k)
        sum += places[std::size_t((Rows - 1) * (Around + 1) + k)][axis] / Around;
    return sum;
}
}

int main()
{
    const Tube model = tube();
    Cloth cloth(model.vertices, model.triangles, model.poles, 3);
    std::vector<Cloth::Point> places;
    Cloth::Motion motion;
    motion.restart = true;
    check(cloth.advance(1.0 / 60, pose(0), motion), "starts");
    motion.restart = false;
    for (int i = 0; i < 180; ++i)
        cloth.advance(1.0 / 60, pose(0), motion);
    cloth.positions(places);
    check(places.size() == model.vertices.size(), "every vertex comes back");
    double seam = 0.0, fixed = 0.0, lowest = 1.0, width = 0.0;
    for (int row = 0; row < Rows; ++row)
        for (std::size_t k = 0; k < 3; ++k)
            seam = std::max(seam, double(std::abs(places[std::size_t(row * (Around + 1))][k] - places[std::size_t(row * (Around + 1) + Around)][k])));
    for (int k = 0; k <= Around; ++k)
        for (std::size_t c = 0; c < 3; ++c)
            fixed = std::max(fixed, double(std::abs(places[std::size_t(k)][c] - model.vertices[std::size_t(k)].position[c])));
    for (const Cloth::Point &p : places)
    {
        lowest = std::min(lowest, double(p[1]));
        width = std::max(width, double(std::hypot(p[0], p[2])));
    }
    check(seam == 0.0 && fixed < 1e-4, "seam closed, upper edge fixed");
    check(lowest > -0.005 && width > 0.30 && width < 0.60, "hangs wide and above the ground");
    check(std::abs(edge(places, 0)) < 0.03 && std::abs(edge(places, 2)) < 0.03, "hangs straight down");

    // Running north (+z): the tube trails, the poles stay inside.
    motion.velocity = {0, 0, 7};
    for (int i = 0; i < 240; ++i)
        cloth.advance(1.0 / 60, pose(0), motion);
    cloth.positions(places);
    const double trailing = edge(places, 2);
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
    std::printf("running: %.1f mm into a pole at most, lower edge trails %.2f m, %.2f ms per step (worst %.2f)\n",
                deepest * 1000, -trailing, total / Frames, slowest);
    check(deepest < 0.03, "poles stay inside");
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
    // The same tube, limp: it sinks towards the poles instead of standing out.
    {
        Tube limp = model;
        for (Cloth::Vertex &vertex : limp.vertices)
            vertex.softness = 1.0f;
        std::array<double, 2> stands{};
        for (std::size_t which = 0; which < 2; ++which)
        {
            Cloth sample(which == 0 ? model.vertices : limp.vertices, model.triangles, model.poles, 3);
            Cloth::Motion rest;
            rest.restart = true;
            sample.advance(1.0 / 60, pose(0), rest);
            rest.restart = false;
            for (int i = 0; i < 300; ++i)
                sample.advance(1.0 / 60, pose(0), rest);
            sample.positions(places);
            for (int k = 0; k < Around; ++k)
            {
                const Cloth::Point &p = places[std::size_t((Rows - 1) * (Around + 1) + k)];
                stands[which] += std::hypot(p[0], p[2]) / Around;
            }
        }
        std::printf("lower edge stands out %.3f m, limp %.3f m\n", stands[0], stands[1]);
        check(stands[1] < stands[0] - 0.02, "soft parts hang limp");
        limp.vertices[0].softness = 1.5f;
        bool refused = false;
        try
        {
            Cloth wrong(limp.vertices, limp.triangles, limp.poles, 3);
        }
        catch (const std::invalid_argument &)
        {
            refused = true;
        }
        check(refused, "softness above 1 is refused");
    }
    {
        // Other axes and another origin: nothing of the cloth stays behind.
        Cloth tumbling(model.vertices, model.triangles, model.poles, 3);
        Cloth::Motion still;
        for (int i = 0; i < 120; ++i)
        {
            still.restart = i == 0;
            tumbling.advance(1.0 / 60, pose(0), still);
        }
        std::vector<Cloth::Point> first, then;
        tumbling.positions(first);
        const Cloth::Transform change{0, 0, 1, 2, 0, 1, 0, -3, -1, 0, 0, 1}; // a quarter turn about the vertical
        std::array<Cloth::Transform, 3> changed = pose(0);
        for (Cloth::Transform &joint : changed)
        {
            const Cloth::Transform old = joint;
            for (std::size_t row = 0; row < 3; ++row)
                for (std::size_t k = 0; k < 4; ++k)
                    joint[4 * row + k] = change[4 * row] * old[k] + change[4 * row + 1] * old[4 + k] + change[4 * row + 2] * old[8 + k]
                        + (k == 3 ? change[4 * row + 3] : 0.0f);
        }
        tumbling.changeAxes(change);
        still.ground = {0, -3, 0};
        tumbling.advance(1.0 / 60, changed, still);
        tumbling.positions(then);
        double off = 0.0;
        for (std::size_t i = 0; i < first.size(); ++i)
        {
            const Vector at = moved(change, {first[i][0], first[i][1], first[i][2]});
            off = std::max(off, std::hypot(at.x - then[i][0], at.y - then[i][1], at.z - then[i][2]));
        }
        check(off < 0.005, "goes over to other axes unnoticed");
        // On a slope, and not held up by any other ground.
        const float s = float(std::numbers::sqrt2 / 2.0);
        still.ground = {0, -2.6f, 1.0f};
        still.upwards = {0, s, s};
        for (int i = 0; i < 120; ++i)
            tumbling.advance(1.0 / 60, changed, still);
        tumbling.positions(then);
        double deepest_in = 0.0, highest = -9.0;
        for (const Cloth::Point &at : then)
        {
            deepest_in = std::max(deepest_in, -double(s * (at[1] + 2.6f) + s * (at[2] - 1.0f)));
            highest = std::max(highest, double(at[1]));
        }
        check(deepest_in < 0.03 && highest < -1.9, "lies on a slope");
    }
    {
        // Carried from a narrower place the fabric keeps its size, lies on a support and
        // goes on from where another one was.
        Tube narrow = model;
        for (Cloth::Vertex &vertex : narrow.vertices)
        {
            vertex.carried = Cloth::Point{0.6f * vertex.position[0], vertex.position[1], 0.6f * vertex.position[2]};
            if (vertex.freedom > 0.0f)
                vertex.hold = 0.1f;
            else
                vertex.carried = vertex.position;
        }
        Cloth limp(narrow.vertices, narrow.triangles, narrow.poles, 3);
        Cloth hanging(model.vertices, model.triangles, model.poles, 3);
        Cloth::Motion still;
        still.reach = 2.0;
        for (int i = 0; i < 120; ++i)
        {
            still.restart = i == 0;
            hanging.advance(1.0 / 60, pose(0), still);
        }
        std::vector<Cloth::Point> first, then;
        hanging.positions(first);
        limp.follow(hanging);
        limp.positions(then);
        double off = 0.0;
        for (std::size_t i = 0; i < first.size(); ++i)
            off = std::max(off, double(std::hypot(first[i][0] - then[i][0], first[i][1] - then[i][1], first[i][2] - then[i][2])));
        check(first.size() == then.size() && off < 1e-4, "goes on from another one");
        Cloth::Support seat;
        seat.place[7] = -0.10f; // its top 0.3 m above the ground
        seat.half = {2.0f, 0.40f, 2.0f};
        still.supports = std::span<const Cloth::Support>(&seat, 1);
        for (int i = 0; i < 240; ++i)
            limp.advance(1.0 / 60, pose(0), still);
        limp.positions(then);
        double lowest_now = 9.0, stretched = 0.0;
        for (const Cloth::Point &at : then)
            lowest_now = std::min(lowest_now, double(at[1]));
        for (std::size_t i = 0; i + 1 < model.triangles.size(); i += 3)
        {
            const std::size_t u = model.triangles[i], v = model.triangles[i + 1];
            const Cloth::Point &p = then[u], &q = then[v], &a0 = model.vertices[u].position, &b0 = model.vertices[v].position;
            stretched = std::max(stretched, double(std::hypot(p[0] - q[0], p[1] - q[1], p[2] - q[2])
                                                   / std::hypot(a0[0] - b0[0], a0[1] - b0[1], a0[2] - b0[2])));
        }
        check(lowest_now > 0.27, "lies on a support");
        check(stretched < 1.5, "the fabric keeps its size");
        still.reach = 0.0;
        check(!limp.advance(1.0 / 60, pose(0), still), "refuses no reach");
    }
    // Unusable input changes nothing.
    std::array<Cloth::Transform, 3> broken = pose(0);
    broken[1][5] = std::nanf("");
    check(!cloth.advance(0.01, broken, motion) && !cloth.advance(-1, pose(0), motion)
        && !cloth.advance(0.01, std::span<const Cloth::Transform>(broken.data(), 2), motion), "refuses broken poses");
    const std::function<bool(const Tube &)> refused = [](const Tube &bad) {
        try
        {
            const Cloth unusable(bad.vertices, bad.triangles, bad.poles, 3);
        }
        catch (const std::invalid_argument &)
        {
            return true;
        }
        return false;
    };
    Tube bad = model;
    bad.triangles[4] = 100000;
    check(refused(bad), "refuses unknown vertices");
    bad = model;
    bad.poles[0].radius = -1;
    check(refused(bad), "refuses broken colliders");
    // Fibres: two strands behind a ball, roots fixed.
    std::vector<Cloth::Vertex> points;
    const std::vector<std::uint32_t> lengths{10, 12};
    for (std::uint32_t length : lengths)
        for (std::uint32_t i = 0; i < length; ++i)
        {
            Cloth::Vertex vertex;
            vertex.position = {length == 10 ? -0.05f : 0.05f, 1.6f - 0.05f * float(i), -0.13f};
            vertex.weights = {1, 0, 0, 0};
            vertex.freedom = i == 0 ? 0.0f : 0.05f * float(i);
            points.push_back(vertex);
        }
    const std::vector<Cloth::Capsule> ball{{0, {-0.03, 1.55, 0}, {0.03, 1.55, 0}, 0.1}};
    Cloth::Material strands;
    strands.shape_rate = 45.0f;
    strands.spread_rate = 0.0f;
    strands.bend_compliance = 1.0e-5f;
    strands.mass_kg = 0.3;
    const std::unique_ptr<Cloth> fibres = Cloth::fibres(points, lengths, ball, 3, strands);
    motion.restart = true;
    fibres->advance(1.0 / 60, pose(0), motion);
    motion.restart = false;
    // Backwards, so that the air pushes the fibres onto the ball.
    motion.velocity = {0, 0, -7};
    for (int i = 0; i < 240; ++i)
        check(fibres->advance(1.0 / 60, pose(0), motion), "fibres moves");
    fibres->positions(places);
    check(places.size() == points.size() && std::abs(places[0][1] - 1.6f) < 1e-4f && std::abs(places[10][1] - 1.6f) < 1e-4f, "roots stay");
    double longest = 0.0, inside = 1.0;
    for (std::size_t i = 0; i < places.size(); ++i)
    {
        inside = std::min(inside, double(std::hypot(std::max(0.0f, std::abs(places[i][0]) - 0.03f), places[i][1] - 1.55f, places[i][2])));
        if (i + 1 < places.size() && i != 9)
            longest = std::max(longest, double(std::hypot(places[i + 1][0] - places[i][0], places[i + 1][1] - places[i][1], places[i + 1][2] - places[i][2])));
    }
    check(longest < 0.053 && inside > 0.095, "fibres keeps its length and off the ball");
    check(places.back()[2] > -0.11f, "fibres flies with the air");
    const std::vector<std::uint32_t> wrong{10, 11};
    try
    {
        Cloth::fibres(points, wrong, ball, 3, strands);
        check(false, "refuses wrong lengths");
    }
    catch (const std::invalid_argument &)
    {
    }
    // Somebody steps up to the tube: it gives way and comes back when he has gone.
    {
        Cloth beside(model.vertices, model.triangles, model.poles, 3);
        check(beside.widths().size() > 15 && std::abs(beside.widths()[2] - 0.44f) < 0.01f && beside.widths()[18] < 0.25f, "widths by height");
        Cloth::Motion near;
        near.around = true;
        near.restart = true;
        beside.advance(1.0 / 60, pose(0), near);
        near.restart = false;
        near.reach = 3.0;
        const std::function<double(double)> farthest = [&](double within) // towards him, near the middle
        {
            beside.positions(places);
            double most = 0.0;
            for (const Cloth::Point &p : places)
                if (std::abs(p[2]) < within)
                    most = std::max(most, double(p[0]));
            return most;
        };
        for (int i = 0; i < 120; ++i)
            beside.advance(1.0 / 60, pose(0), near);
        const double free = farthest(0.03);
        std::array<Cloth::Obstacle, 1> leg{{{{0, 0.05f, 0}, {0, 1.0f, 0}, 0.07f}}};
        near.obstacles = leg;
        for (int i = 0; i < 180; ++i)
        {
            leg[0].from[0] = leg[0].to[0] = float(std::max(0.38, 1.2 - 0.01 * i));
            check(beside.advance(1.0 / 60, pose(0), near), "moves beside somebody");
        }
        check(free > 0.40 && farthest(0.03) < 0.33, "in front of his leg");
        std::vector<Cloth::Point> before = places;
        double twitch = 0.0;
        for (int i = 0; i < 60; ++i)
        {
            beside.advance(1.0 / 60, pose(0), near);
            beside.positions(places);
            for (std::size_t k = 0; k < places.size(); ++k)
                twitch = std::max(twitch, double(std::hypot(places[k][0] - before[k][0], places[k][1] - before[k][1], places[k][2] - before[k][2])));
            before = places;
        }
        check(twitch < 0.003, "and calm");
        near.obstacles = {};
        for (int i = 0; i < 180; ++i)
            beside.advance(1.0 / 60, pose(0), near);
        check(std::abs(farthest(0.03) - free) < 0.04, "swings back");
        // Another tube as wide: both end half-way.
        const std::vector<float> widths = beside.widths();
        const std::array<Cloth::Hanging, 1> other{{{{0.6f, 0, 0}, widths}}};
        near.others = other;
        for (int i = 0; i < 180; ++i)
            beside.advance(1.0 / 60, pose(0), near);
        check(farthest(0.25) < 0.315 && farthest(0.25) > 0.25, "half-way between two");
        const std::array<Cloth::Obstacle, 1> nowhere{{{{NAN, 0, 0}, {0, 0, 0}, 0.1f}}};
        near.obstacles = nowhere;
        check(!beside.advance(1.0 / 60, pose(0), near), "refuses obstacles nowhere");
    }
    // One-sided contact.
    {
        Cloth sided(model.vertices, model.triangles, model.poles, 3);
        Cloth::Motion press;
        press.restart = true;
        sided.advance(1.0 / 60, pose(0), press);
        press.restart = false;
        press.reach = 3.0;
        const std::function<double()> over = [&]()
        {
            std::vector<Cloth::Point> now;
            sided.positions(now);
            double most = -1.0;
            for (const Cloth::Point &p : now)
                if (std::abs(p[2]) < 0.05f && std::abs(p[1] - 0.5f) < 0.035f)
                    most = std::max(most, double(p[0]));
            return most;
        };
        for (int i = 0; i < 60; ++i)
            sided.advance(1.0 / 60, pose(0), press);
        const double free = over();
        const std::array<Cloth::Obstacle, 1> bar{{{{float(free) - 0.08f, 0.5f, -0.1f}, {float(free) - 0.08f, 0.5f, 0.1f}, 0.06f, 1.0e9f, {-1, 0, 0}}}};
        press.obstacles = bar;
        for (int i = 0; i < 180; ++i)
            check(sided.advance(1.0 / 60, pose(0), press), "advances with one-sided contact");
        std::printf("one-sided contact: %.3f m, free %.3f m\n", over(), free);
        check(over() < free - 0.09, "resolved in the given direction");
        press.obstacles = {};
        for (int i = 0; i < 240; ++i)
            sided.advance(1.0 / 60, pose(0), press);
        check(over() > free - 0.05, "recovers without it");
    }
    // Tilted ground plane.
    for (const double degrees : {0.0, 15.0, 30.0})
    {
        Cloth tilted(model.vertices, model.triangles, model.poles, 3);
        const double climbs = std::tan(degrees / 57.29578);
        Cloth::Motion stand;
        stand.around = true;
        stand.shell_top = 10.0f;
        stand.upwards = {float(-climbs / std::hypot(1.0, climbs)), float(1.0 / std::hypot(1.0, climbs)), 0.0f};
        stand.restart = true;
        tilted.advance(1.0 / 60, pose(0), stand);
        stand.restart = false;
        for (int i = 0; i < 150; ++i)
            check(tilted.advance(1.0 / 60, pose(0), stand), "advances on a tilted plane");
        std::vector<Cloth::Point> now, then;
        tilted.positions(then);
        tilted.advance(1.0 / 60, pose(0), stand);
        tilted.positions(now);
        double deepest = 0.0, moved = 0.0;
        for (std::size_t k = 0; k < now.size(); ++k)
        {
            deepest = std::max(deepest, climbs * double(now[k][0]) - double(now[k][1]));
            moved = std::max(moved, double(std::hypot(now[k][0] - then[k][0], now[k][1] - then[k][1], now[k][2] - then[k][2])));
        }
        std::printf("plane tilted by %.0f degrees: penetration %.3f m, %.4f m per frame\n", degrees, deepest, moved);
        check(deepest < 0.005, "above the plane");
        check(moved < 0.010, "stable");
    }
    // Turning on the spot beside somebody it turns along instead of winding itself up.
    {
        Cloth turned(model.vertices, model.triangles, model.poles, 3);
        Cloth::Motion near;
        near.around = true;
        const std::array<Cloth::Obstacle, 1> far_away{{{{5, 0, 0}, {5, 1, 0}, 0.1f}}};
        near.obstacles = far_away;
        near.restart = true;
        turned.advance(1.0 / 60, pose(0), near);
        near.restart = false;
        double heading = 0.0, most = 0.0;
        for (int i = 0; i < 300; ++i)
        {
            near.turning = i > 60 && i < 240 ? 2.0 : 0.0;
            heading += near.turning / 60;
            turned.advance(1.0 / 60, pose(0, heading), near);
            turned.positions(places);
            double behind = 0.0;
            for (int k = 0; k < Around; ++k)
            {
                const Cloth::Point &p = places[std::size_t((Rows - 1) * (Around + 1) + k)];
                behind += std::remainder(std::atan2(p[0], p[2]) - 2 * std::numbers::pi * k / Around - heading, 2 * std::numbers::pi) / Around;
            }
            most = std::max(most, std::abs(behind));
        }
        std::printf("turning it lags %.0f degrees\n", most * 180 / std::numbers::pi);
        check(most < 0.5, "turns along");
    }
    // Limp and flat on the ground the upper half stays above the lower one.
    {
        std::vector<Cloth::Vertex> limp = model.vertices;
        for (Cloth::Vertex &vertex : limp)
        {
            vertex.hold = vertex.freedom > 0.0f ? 0.0f : 1.0f;
            vertex.softness = 1.0f;
        }
        Cloth layers(limp, model.triangles, {}, 3);
        // On its side: what was up points along z.
        std::array<Cloth::Transform, 3> lying;
        lying.fill({1, 0, 0, 0, 0, 0, -1, 0.17f, 0, 1, 0, 0});
        Cloth::Motion down;
        down.restart = true;
        down.reach = 4.0;
        layers.advance(1.0 / 60, lying, down);
        down.restart = false;
        for (int i = 0; i < 240; ++i)
            check(layers.advance(1.0 / 60, lying, down), "sinks");
        layers.positions(places);
        // Above each other: mirrored at the middle plane.
        int crossed = 0, pairs = 0;
        for (int row = 2; row < Rows; ++row)
            for (int k = 0; k < Around / 4 - 3; ++k, ++pairs)
                crossed += places[std::size_t(row * (Around + 1) + Around / 2 - k)][1] < places[std::size_t(row * (Around + 1) + k)][1] + 0.004f;
        std::printf("limp layers touch at %d of %d places\n", crossed, pairs);
        check(crossed * 5 < pairs, "layers stay apart");
    }
    if (failures == 0)
        std::puts("Cloth tests passed");
    return failures == 0 ? 0 : 1;
}
