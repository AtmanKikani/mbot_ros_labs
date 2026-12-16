// Offline checks of the driving code for Event 2: distance grid, A* planner, pure pursuit in localization settings and
// the safety layer, closed loop in synthetic mazes. No ROS graph, no robot: runs anywhere in a few seconds.
//
//   ros2 run mbot_nav nav_check [seeds]
//
// Robot: first-order wheel lag 0.1 s, pose noise 2 mm / 0.15 deg and 60 ms old, lidar at 7.6 Hz with 3 mm noise, blind
// below 0.12 m, each scan 45 ms old when it arrives. "Gap" is the true distance between the robot's outline and the
// nearest wall; 0 or less is a contact.
#include <chrono>
#include <cstdio>
#include <deque>
#include <random>
#include <rcutils/logging.h>
#include "controllers/pure_pursuit_controller.hpp"
#include "planners/astar_planner.hpp"
#include "safety_layer.hpp"

using geometry_msgs::msg::Pose2D;
struct Seg { double x0, y0, x1, y1; };
static double envd(const char* n, double v) { const char* e = std::getenv(n); return e ? std::atof(e) : v; }
static Pose2D P(double x, double y, double t) { Pose2D p; p.x = x; p.y = y; p.theta = t; return p; }
static double segDist(const Seg& s, double x, double y)
{
    const double dx = s.x1 - s.x0, dy = s.y1 - s.y0, l = dx * dx + dy * dy, t = l > 0 ? std::clamp(((x - s.x0) * dx + (y - s.y0) * dy) / l, 0.0, 1.0) : 0.0;
    return std::hypot(x - s.x0 - t * dx, y - s.y0 - t * dy);
}

// Random maze of nx x ny cells: spanning tree, with a few extra openings
struct Maze { double c; int nx, ny; std::vector<Seg> walls; nav_msgs::msg::OccupancyGrid map; };
static nav_msgs::msg::OccupancyGrid draw(const std::vector<Seg>& walls, double w, double h)
{
    nav_msgs::msg::OccupancyGrid m; m.info.resolution = 0.02f; m.info.width = m.info.height = 500;
    m.info.origin.position.x = -5 + 0.5 * w; m.info.origin.position.y = -5 + 0.5 * h; m.data.assign(250000, -1);
    const double r = 0.02;
    auto at = [&](double x, double y) -> int8_t& { return m.data[(int)std::floor((y - m.info.origin.position.y) / r) * 500 + (int)std::floor((x - m.info.origin.position.x) / r)]; };
    for (double x = r / 2; x < w; x += r) for (double y = r / 2; y < h; y += r) at(x, y) = 12;
    for (auto& s : walls) { const double L = std::hypot(s.x1 - s.x0, s.y1 - s.y0); for (double u = 0; u <= L; u += 0.005) at(s.x0 + (s.x1 - s.x0) * u / L, s.y0 + (s.y1 - s.y0) * u / L) = 97; }
    return m;
}
static Maze makeMaze(int seed, double cell, int nx, int ny)
{
    std::mt19937 g(seed); Maze m; m.c = cell; m.nx = nx; m.ny = ny;
    std::vector<int> root(nx * ny); for (int i = 0; i < nx * ny; ++i) root[i] = i;
    auto find = [&](int i) { while (root[i] != i) i = root[i]; return i; };
    struct E { int a, b; Seg s; }; std::vector<E> e;
    for (int y = 0; y < ny; ++y) for (int x = 0; x < nx; ++x) {
        if (x + 1 < nx) e.push_back({y * nx + x, y * nx + x + 1, {(x + 1) * cell, y * cell, (x + 1) * cell, (y + 1) * cell}});
        if (y + 1 < ny) e.push_back({y * nx + x, (y + 1) * nx + x, {x * cell, (y + 1) * cell, (x + 1) * cell, (y + 1) * cell}}); }
    std::shuffle(e.begin(), e.end(), g);
    for (auto& k : e) { const int a = find(k.a), b = find(k.b); if (a != b) root[a] = b; else if (g() % 100 > 25) m.walls.push_back(k.s); }
    const double W = nx * cell, H = ny * cell;
    for (Seg s : {Seg{0, 0, W, 0}, Seg{W, 0, W, H}, Seg{W, H, 0, H}, Seg{0, H, 0, 0}}) m.walls.push_back(s);
    m.map = draw(m.walls, W, H);
    return m;
}

struct Robot {
    double x, y, th, v{0}, w{0}, t{0}; const std::vector<Seg>& walls; std::mt19937 g; SafetyLayer safe; double next_scan{0}, gap{9}, travelled{0};
    std::deque<std::array<double, 4>> past; std::vector<std::pair<double, std::vector<std::pair<double, double>>>> pending;
    PurePursuitController pp; double vmin_mid{9}; bool blocked{false}; int blocked_ticks{0};
    Robot(double x_, double y_, double th_, const std::vector<Seg>& W, int seed) : x(x_), y(y_), th(th_), walls(W), g(seed)
    {   // the localization-mode settings of controller_node
        pp.applyMode("precise"); pp.goal_threshold = 0.008; pp.heading_threshold = 0.02; pp.angular_speed_limit = 1.2; pp.fine_approach = true; pp.latency = envd("LAT", 0.08); past.push_back({0, x, y, th});
    }
    double n(double s) { return std::normal_distribution<double>(0, s)(g); }
    std::array<double, 4> ago(double dt) { for (auto& p : past) if (p[0] >= t - dt - 1e-9) return p; return past.back(); }
    void outline() {   // rectangle cut by the turning circle, as in safety_layer.hpp
        for (int i = 0; i < 72; ++i) { const double a = i * M_PI / 36, c = cos(a), s = sin(a); const double q = std::min({0.126, c > 1e-9 ? .054 / c : 9.0, std::fabs(s) > 1e-9 ? .1 / std::fabs(s) : 9.0});
            const double X = x + q * cos(th + a), Y = y + q * sin(th + a); for (auto& z : walls) gap = std::min(gap, segDist(z, X, Y)); } }
    void scan() {   // from the pose 45 ms + half a period ago, delivered now
        const auto p = ago(0.045 + 0.066); std::vector<std::pair<double, double>> pts;
        for (int k = 0; k < 360; ++k) { const double a = p[3] + k * M_PI / 180, c = cos(a), s = sin(a); double best = 9;
            for (auto& q : walls) { const double dx = q.x1 - q.x0, dy = q.y1 - q.y0, D = c * dy - s * dx; if (std::fabs(D) < 1e-9) continue; const double u = ((q.x0 - p[1]) * dy - (q.y0 - p[2]) * dx) / D, z = ((q.x0 - p[1]) * s - (q.y0 - p[2]) * c) / D; if (u > 0 && z >= 0 && z <= 1) best = std::min(best, u); }
            if (best < 0.12 || best > 0.7) { continue; } best += n(0.003); for (int j = 0; j < 3; ++j) pts.push_back({p[1] + best * c, p[2] + best * s}); }
        safe.addPoints(pts, {p[1], p[2], p[3]}, t); }
    void move(double cv, double cw, bool safety) {   // one 50 ms control tick
        if (t >= next_scan) { scan(); next_scan = t + 0.132; }
        const auto o = ago(0.03);
        if (safety) { const auto l = safe.limit({o[1], o[2], o[3]}, cv, cw, t); if (l.scale < 1) { cv = l.v; cw = l.w; pp.setLastCommand(cv, cw); } blocked_ticks = l.blocked ? blocked_ticks + 1 : 0; }
        for (int i = 0; i < 10; ++i) { v += (cv - v) * 0.05; w += (cw - w) * 0.05; x += v * cos(th) * 0.005; y += v * sin(th) * 0.005; th += w * 0.005; t += 0.005; travelled += std::fabs(v) * 0.005; past.push_back({t, x, y, th}); if (past.size() > 100) past.pop_front(); }
        outline(); }
    Pose2D seen() { const auto p = ago(0.06); return P(p[1] + n(0.002), p[2] + n(0.002), p[3] + n(0.0026)); }
    void tick(bool safety = true) { const auto q = seen(); const auto c = pp.computeVelocityCommands(q.x, q.y, q.theta); move(c.linear.x, c.angular.z, safety); }
    void plan(const std::vector<Pose2D>& p) { const auto q = seen(); pp.setPlan(p, q.x, q.y, q.theta); }
};
static double med(std::vector<double> v) { if (v.empty()) return NAN; std::sort(v.begin(), v.end()); return v[v.size() / 2]; }
static double mx(const std::vector<double>& v) { double m = 0; for (double a : v) m = std::max(m, a); return m; }
static double mn(const std::vector<double>& v) { double m = 1e9; for (double a : v) m = std::min(m, a); return m; }

int main(int argc, char** argv)
{
    const int seeds = argc > 1 ? std::atoi(argv[1]) : 40; int bad = 0; using clk = std::chrono::steady_clock;
    auto check = [&](bool ok, const char* what) { std::printf("  %s  %s\n", ok ? "pass" : "FAIL", what); bad += !ok; };
    if (rcutils_logging_set_logger_level("pure_pursuit_controller", 40) != RCUTILS_RET_OK) return 2;

    std::puts("1. Distance grid");
    {
        std::mt19937 g(1); nav_msgs::msg::OccupancyGrid m; m.info.width = 120; m.info.height = 90; m.info.resolution = 0.02f; m.data.assign(120 * 90, 10);
        for (int i = 0; i < 60; ++i) m.data[g() % m.data.size()] = 80;
        ObstacleDistanceGrid d; d.computeDistFromMap(m); double e = 0;
        for (int y = 0; y < 90; ++y) for (int x = 0; x < 120; ++x) { double b = 1e9; for (int i = 0; i < 120 * 90; ++i) if (m.data[i] >= 50) b = std::min(b, std::hypot(i % 120 - x, i / 120 - y)); e = std::max(e, std::fabs(0.02 * b - d.getDistance(x, y))); }
        std::printf("  largest difference from brute force %.6f m\n", e); check(e < 1e-5, "exact"); check(d.getDistance(-1, 5) == 0 && d.getDistance(120, 5) == 0, "outside the map is 0");
        d.setDiscs({{1.2, 0.9, 0.06}}); check(d.getDistance(60, 45) == 0 && d.getDistance(67, 45) < 0.09, "disc obstacle");
        const auto big = makeMaze(3, 0.626, 6, 4); const auto t0 = clk::now(); for (int i = 0; i < 20; ++i) d.computeDistFromMap(big.map);
        std::printf("  500 x 500 cells with one disc: %.1f ms\n", std::chrono::duration<double, std::milli>(clk::now() - t0).count() / 20);
    }

    std::puts("2. Planner in random mazes, every goal reachable");
    for (double cell : {0.50, 0.55, 0.626}) {
        int n = 0, fail = 0; std::vector<double> clr, ms, ratio, wp;
        for (int s = 0; s < seeds; ++s) {
            const auto m = makeMaze(100 + s, cell, 6, 4); ObstacleDistanceGrid d; d.computeDistFromMap(m.map); AStarPlanner a; std::mt19937 g(s); std::uniform_real_distribution<double> U(0, 1);
            for (int k = 0; k < 5; ++k) { auto rnd = [&] { return P(((int)(U(g) * 6) + .5 + .2 * (U(g) - .5)) * cell, ((int)(U(g) * 4) + .5 + .2 * (U(g) - .5)) * cell, 0); };
                const auto S = rnd(), G = rnd(); mbot_interfaces::msg::Pose2DArray p; const auto t0 = clk::now(); const bool ok = a.planPath(d, S, G, p); ms.push_back(std::chrono::duration<double, std::milli>(clk::now() - t0).count()); ++n;
                if (!ok || a.goalError() > 0 || std::hypot(p.poses.back().x - G.x, p.poses.back().y - G.y) > 1e-6) { ++fail; continue; }
                double c = 9; auto q = S; for (auto& w : p.poses) { for (int i = 0; i <= 50; ++i) for (auto& z : m.walls) c = std::min(c, segDist(z, q.x + (w.x - q.x) * i / 50, q.y + (w.y - q.y) * i / 50)); q = w; }
                clr.push_back(c); wp.push_back(p.poses.size()); } }
        std::printf("  cells %.3f m: %d plans, %d failed, closest to a wall %.3f m (median %.3f), %.0f waypoints (median), %.0f ms median, %.0f max\n", cell, n, fail, mn(clr), med(clr), med(wp), med(ms), mx(ms));
        check(fail == 0 && mn(clr) > 0.125, "all found, centre never closer than the turning radius");
    }
    {
        const auto m = makeMaze(5, 0.626, 3, 3); ObstacleDistanceGrid d; d.computeDistFromMap(m.map); AStarPlanner a; mbot_interfaces::msg::Pose2DArray p;
        bool ok = a.planPath(d, P(0.09, 0.313, 0), P(0.313, 0.313, 0), p); check(ok && a.goalError() == 0, "start 9 cm from a wall: gets out");
        ok = a.planPath(d, P(0.313, 0.313, 0), P(0.05, 0.313, 0), p); check(ok && a.goalError() < 0.15 && p.poses.back().x > 0.15, "goal 5 cm from a wall: nearest reachable point");
        ok = a.planPath(d, P(0.313, 0.313, 0), P(-0.6, 0.313, 0), p); check(!ok, "goal outside the maze: no path");
    }

    std::puts("3. Closed loop through mazes to an exact pose (cells 0.626 and 0.52 m)");
    for (double cell : {0.626, 0.52}) {
        std::vector<double> e, a, gap, sp; int stuck = 0;
        for (int s = 0; s < seeds; ++s) {
            const auto m = makeMaze(500 + s, cell, 5, 4); ObstacleDistanceGrid d; d.computeDistFromMap(m.map); AStarPlanner pl; std::mt19937 g(s); std::uniform_real_distribution<double> U(0, 1);
            const auto S = P(.5 * cell, .5 * cell, 6.28 * U(g)), G = P((3 + (int)(U(g) * 2) + .5) * cell, ((int)(U(g) * 4) + .5) * cell, 6.28 * U(g)); mbot_interfaces::msg::Pose2DArray p; if (!pl.planPath(d, S, G, p)) { ++stuck; continue; }
            p.poses.back().theta = G.theta; Robot r(S.x, S.y, S.theta, m.walls, s); for (int i = 0; i < 4; ++i) r.move(0, 0, true); r.plan(p.poses); double ex = 9;
            while (!r.pp.done() && r.t < 120) r.tick();
            for (int c = 0; c < 4; ++c) { for (int i = 0; i < 10; ++i) r.move(0, 0, true); ex = std::hypot(r.x - G.x, r.y - G.y); const auto q = r.seen(); if (std::hypot(q.x - G.x, q.y - G.y) <= 0.012 && std::fabs(wrapToPi(q.theta - G.theta)) < .03) break; r.plan({G}); const double t0 = r.t; while (!r.pp.done() && r.t < t0 + 20) r.tick(); }
            if (r.t >= 120) ++stuck;
            e.push_back(100 * ex); a.push_back(57.3 * std::fabs(wrapToPi(r.th - G.theta))); gap.push_back(1000 * r.gap); sp.push_back(r.travelled / r.t); }
        std::printf("  cells %.3f m: %zu runs, %d stuck | end error median %.1f cm, worst %.1f; %.1f deg, worst %.1f | smallest gap to a wall %.0f mm (median %.0f) | mean speed %.2f m/s\n", cell, e.size(), stuck, med(e), mx(e), med(a), mx(a), mn(gap), med(gap), med(sp));
        check(stuck == 0 && mn(gap) > 5 && mx(e) < 2.0, "no contact, all within 2 cm");
    }

    std::puts("4. Small corrections in the middle of a 0.626 m cell");
    {
        const std::vector<Seg> box{{-.313, -.313, .313, -.313}, {.313, -.313, .313, .313}, {.313, .313, -.313, .313}, {-.313, .313, -.313, -.313}}; std::vector<double> e, tm, turn;
        for (int k = 0; k < 24; ++k) for (double d : {0.01, 0.02, 0.03}) { Robot r(0, 0, 0, box, k); for (int i = 0; i < 4; ++i) r.move(0, 0, true); const double b = k * M_PI / 12; const auto G = P(d * cos(b), d * sin(b), 0); r.plan({G}); double w = 0; const double t0 = r.t; double th = r.th;
            while (!r.pp.done() && r.t < 30) { r.tick(); w += std::fabs(r.th - th); th = r.th; } for (int i = 0; i < 6; ++i) r.move(0, 0, true); e.push_back(100 * std::hypot(r.x - G.x, r.y - G.y)); tm.push_back(r.t - t0); turn.push_back(57.3 * w); }
        std::printf("  72 corrections of 1-3 cm: error after one %.2f cm median, %.2f worst | %.1f s median, %.1f max | turned %.0f deg median, %.0f max\n", med(e), mx(e), med(tm), mx(tm), med(turn), mx(turn)); check(mx(e) < 1.4 && mx(turn) < 200, "one or two corrections are enough, never more than 90 deg there and back");
    }

    std::puts("5. Replanning twice a second while driving 3 m straight");
    for (bool re : {false, true}) {
        const std::vector<Seg> hall{{-1, -.3, 5, -.3}, {-1, .3, 5, .3}}; Robot r(0, 0, 0, hall, 1); r.plan({P(3, 0, 0)}); double lo = 9; int k = 0; while (!r.pp.done() && r.t < 60) { if (re && ++k % 10 == 0 && r.x < 2.8) r.plan({P(3, 0, 0)}); r.tick(); if (r.x > .3 && r.x < 2.7) lo = std::min(lo, r.v); }
        std::printf("  %s: %.1f s, slowest in the middle %.2f m/s\n", re ? "with replans" : "one plan    ", r.t, lo); if (re) check(lo > 0.22, "no stutter");
    }

    std::puts("6. A wall the map doesn't know, across the path");
    {
        std::vector<double> gap; for (int s = 0; s < 20; ++s) { std::vector<Seg> w{{-1, -.3, 5, -.3}, {-1, .3, 5, .3}, {1.0 + .01 * s, -.3, 1.0 + .01 * s, .3}}; Robot r(0, 0, 0, w, s); r.plan({P(3, 0, 0)}); while (r.t < 8) r.tick(); gap.push_back(1000 * r.gap); }
        std::printf("  20 runs: stopped %.0f to %.0f mm before it\n", mn(gap), mx(gap)); check(mn(gap) > 5 && mx(gap) < 60, "stops in front of it");
        std::vector<double> g2; for (int s = 0; s < 20; ++s) { std::vector<Seg> w{{-1, -.3, 5, -.3}, {-1, .3, 5, .3}}; Robot r(0, 0, 0, w, s); r.plan({P(3, 0, 0)}); while (r.t < 8) { r.tick(); if (w.size() == 2 && r.t > 3) w.push_back({r.x + .054 + .16, -.3, r.x + .054 + .16, .3}); } g2.push_back(1000 * r.gap); }
        std::printf("  appearing 16 cm ahead at full speed: stopped %.0f to %.0f mm before it\n", mn(g2), mx(g2)); check(mn(g2) > 0, "no contact");
    }

    std::puts("7. Turning on the spot beside a wall");
    for (double d : {0.160, 0.140, 0.130, 0.115}) {
        std::vector<Seg> w{{-1, -d, 1, -d}}; Robot r(0, 0, 0, w, 3); for (int i = 0; i < 6; ++i) r.move(0, 0, true); double turned = 0, th = r.th; while (r.t < 15) { r.move(0, 0.8, true); turned += r.th - th; th = r.th; }
        std::printf("  wall %.0f mm from the axle: turned %.0f deg in 15 s, gap %.0f mm\n", 1000 * d, 57.3 * turned, 1000 * r.gap); check(r.gap > 0.003 && (d < 0.159 || turned > 6), d < 0.159 ? "no contact" : "free to turn");
    }
    std::printf("\n%d checks failed\n", bad);
    return bad ? 1 : 0;
}
