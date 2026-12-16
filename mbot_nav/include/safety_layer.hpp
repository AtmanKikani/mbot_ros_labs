#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <unordered_map>
#include <vector>

// Last check before a command reaches the wheels: would the robot's outline touch anything the lidar has seen?
//
// The outline is swept along the arc of the command. Far from a contact nothing changes; closer, speed and turn rate
// are scaled down together (same arc) so the robot can always stop in front of it; at the contact the command becomes
// zero. Only motions that get closer are stopped, so the robot can still turn or back away from a wall, and passing
// 3 cm beside a wall is fine.
//
// Points are kept in the odometry frame for a few seconds, because the lidar is blind closer than about 15 cm: a wall
// beside the robot disappears from the scan just when it matters.
class SafetyLayer
{
public:
    struct Pose { double x{0}, y{0}, th{0}; };
    struct Result { double v{0}, w{0}; bool blocked{false}; double scale{1.0}, nearest{1.0}; };

    // ---- tunables (exposed by controller_node as safety_*) ----
    // Outline around the axle centre, from the CAD mesh: a rectangle cut by the circle that turning on the spot sweeps
    // (the rear tapers to the caster; with square corners the robot could never turn beside a wall).
    double front = 0.054, rear = 0.126, half_width = 0.100;  // m
    double turn_radius = 0.126;    // m
    double margin = 0.012;         // m kept free around the outline
    double reaction = 0.30;        // s: lidar age + control period + wheel lag
    double decel = 0.5;            // m/s^2
    double near_distance = 0.035;  // m: with something this close to the outline ...
    double near_speed = 0.12;      // m/s ... drive no faster than this
    double memory = 3.0;           // s
    double range = 0.60;           // m: ignore anything further from the robot
    double min_hits = 3;           // rays that must agree before they count as an obstacle

    // Points of one scan in the odometry frame, the robot's position then, and the time (s).
    void addPoints(const std::vector<std::pair<double, double>>& pts, const Pose& robot, double t)
    {
        for (const auto& [x, y] : pts) {
            if (std::hypot(x - robot.x, y - robot.y) > range) continue;
            Cell& c = cells_[key(x, y)];
            if (t - c.t > memory) c = Cell{};
            c.x = x; c.y = y; c.t = t; c.n = std::min(c.n + 1, 100);
        }
        for (auto it = cells_.begin(); it != cells_.end();) it = (t - it->second.t > memory) ? cells_.erase(it) : std::next(it);
    }
    void clear() { cells_.clear(); }

    Result limit(const Pose& robot, double v, double w, double t) const
    {
        Result r; r.v = v; r.w = w;
        const double speed = std::fabs(v) + std::fabs(w) * turn_radius;   // fastest point of the outline

        struct Q { double x, y, thr; int n; };
        std::vector<Q> q; std::vector<std::pair<double, int>> gap;
        const double c = std::cos(robot.th), s = std::sin(robot.th);
        for (const auto& [k, e] : cells_) {
            if (t - e.t > memory) continue;
            const double dx = e.x - robot.x, dy = e.y - robot.y;
            if (std::hypot(dx, dy) > range) continue;
            const double x = c * dx + s * dy, y = -s * dx + c * dy, d0 = outlineDistance(x, y);
            if (d0 < -0.02) continue;                            // inside the robot: its own parts
            q.push_back({x, y, std::min(margin, d0 - 0.003), e.n});   // already closer than the margin: may not get closer
            gap.push_back({d0, e.n});
        }
        r.nearest = earliest(gap, 1.0);
        if (speed < 1e-3) return r;

        // Time until the first contact along the arc
        const double horizon = std::max(1.0, reaction + speed / decel + 0.2), dt = 0.04;
        std::vector<std::pair<double, int>> hit;
        for (const auto& p : q)
            for (double tt = dt; tt <= horizon; tt += dt) {
                const double th = w * tt;
                const double X = std::fabs(w) < 1e-6 ? v * tt : v / w * std::sin(th), Y = std::fabs(w) < 1e-6 ? 0.0 : v / w * (1.0 - std::cos(th));
                const double a = std::cos(th), b = std::sin(th), dx = p.x - X, dy = p.y - Y;
                if (outlineDistance(a * dx + b * dy, -b * dx + a * dy) < p.thr) { hit.push_back({tt - dt, p.n}); break; }
            }
        const double tc = earliest(hit, -1.0);
        double allowed = speed;
        if (tc >= 0.0) {
            const double free = speed * tc;
            allowed = decel * (-reaction + std::sqrt(reaction * reaction + 2.0 * free / decel));   // stops within `free`
            if (allowed < 0.03) { r.v = r.w = 0.0; r.scale = 0.0; r.blocked = true; return r; }
        }
        if (r.nearest < near_distance && std::fabs(v) > near_speed) allowed = std::min(allowed, speed * near_speed / std::fabs(v));
        r.scale = std::min(1.0, allowed / speed);
        r.v *= r.scale; r.w *= r.scale;
        return r;
    }

    // Distance from a point in the robot frame to the outline, negative inside. Never more than the true distance.
    double outlineDistance(double x, double y) const
    {
        const double dx = std::max(-rear - x, x - front), dy = std::fabs(y) - half_width;
        const double box = std::hypot(std::max(dx, 0.0), std::max(dy, 0.0)) + std::min(std::max(dx, dy), 0.0);
        return std::max(box, std::hypot(x, y) - turn_radius);
    }

private:
    struct Cell { double x{0}, y{0}, t{-1e9}; int n{0}; };
    std::unordered_map<int64_t, Cell> cells_;
    static int64_t key(double x, double y)
    {
        return (static_cast<int64_t>(std::floor(x / 0.01)) << 32) ^ (static_cast<int64_t>(std::floor(y / 0.01)) & 0xffffffffLL);
    }
    // Smallest value that at least min_hits rays agree on, or `none`.
    double earliest(std::vector<std::pair<double, int>>& a, double none) const
    {
        std::sort(a.begin(), a.end());
        int n = 0;
        for (const auto& [value, hits] : a) if ((n += hits) >= min_hits) return value;
        return none;
    }
};
