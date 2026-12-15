// Monte Carlo of the raceline controller around the Event 1 cones: real controller code, measured drive model,
// the robot's true outline, and random errors in everything we can't place or know exactly.
//
//   ros2 run mbot_nav raceline_sim file=line.csv vbat=10.8 runs=200 cone_radius=0.035
//   errors (1 sigma): start_mm=5 start_deg=0.5 cone_mm=8 gyro_pct=0.3 dist_pct=0.4 top_pct=3 ; scale 0 = perfect
//   drive: tau= and dead= (s, wheel lag and dead time), sag= (V lost once moving), top= (real / modelled top speed)
//   any RacelineController parameter: tracking_length= margin= speed_scale= pose_latency= wheel_lag= max_accel= ...
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <deque>
#include <fstream>
#include <map>
#include <random>
#include <string>
#include <vector>
#include "controllers/raceline_controller.hpp"
#include "utils.hpp"

using geometry_msgs::msg::Pose2D;

static double boxDist(double px, double py, double x0, double x1, double hy)
{
    const double dx = std::max(x0 - px, px - x1), dy = std::fabs(py) - hy;
    return std::hypot(std::max(dx, 0.0), std::max(dy, 0.0)) + std::min(std::max(dx, dy), 0.0);
}

int main(int argc, char** argv)
{
    std::map<std::string, std::string> kv;
    for (int i = 1; i < argc; ++i) {
        const std::string s = argv[i]; const auto e = s.find('=');
        if (e != std::string::npos) kv[s.substr(0, e)] = s.substr(e + 1);
    }
    auto get = [&](const char* k, double d) { return kv.count(k) ? std::atof(kv[k].c_str()) : d; };
    std::vector<Pose2D> line;
    std::ifstream in(kv["file"]);
    for (std::string l; std::getline(in, l);) {
        Pose2D p;
        if (std::sscanf(l.c_str(), "%lf,%lf,%lf", &p.x, &p.y, &p.theta) == 3) line.push_back(p);
    }
    if (line.size() < 20) { std::fprintf(stderr, "file=<raceline csv> needed\n"); return 1; }

    const int runs = (int)get("runs", 200);
    const double vbat = get("vbat", 10.8), rc = get("cone_radius", 0.035), scale = get("scale", 1.0), B = 0.08695;
    const double sag = get("sag", 0.0), top = get("top", 1.0), dead = get("dead", 0.0);
    const double tau0 = get("tau", 0.08), delay0 = get("odom_delay", 0.03), ctrl_dt = 0.05;
    std::mt19937 rng((unsigned)get("seed", 1));
    std::normal_distribution<double> N(0, 1);
    std::uniform_real_distribution<double> U(0, 1);
    auto g = [&](double sigma) { return scale * sigma * std::clamp(N(rng), -2.5, 2.5); };
    std::vector<double> T, C, E, Eend, Hend;
    int hits = 0, aborts = 0;
    std::array<int, 6> who{};
    FILE* csv = kv.count("csv") ? std::fopen(kv["csv"].c_str(), "w") : nullptr;
    if (csv) std::fprintf(csv, "run,t,x,y,th,v,w,ey\n");

    for (int r = 0; r < runs; ++r) {
        RacelineController rl;
        std::map<std::string, double*> f = {{"tracking_length", &rl.tracking_length}, {"margin", &rl.margin},
            {"speed_scale", &rl.speed_scale}, {"pose_latency", &rl.pose_latency}, {"wheel_lag", &rl.wheel_lag},
            {"max_accel", &rl.max_accel}, {"max_decel", &rl.max_decel}, {"max_lateral_accel", &rl.max_lateral_accel},
            {"max_yaw_accel", &rl.max_yaw_accel}, {"abort_error", &rl.abort_error},
            {"end_heading_tolerance", &rl.end_heading_tolerance}, {"end_turn_rate", &rl.end_turn_rate}};
        for (auto& p : f) if (kv.count(p.first)) *p.second = std::atof(kv[p.first].c_str());
        rl.setBatteryVoltage(vbat);

        // This run's world: where the robot and cones really are, and how wrong our constants are
        const double c0 = std::cos(line[0].theta), s0 = std::sin(line[0].theta);
        const double ex = g(get("start_mm", 5) / 1000), eyy = g(get("start_mm", 5) / 1000);
        double x = line[0].x + ex * c0 - eyy * s0, y = line[0].y + ex * s0 + eyy * c0;
        double th = line[0].theta + g(get("start_deg", 0.5) * M_PI / 180);
        std::array<std::array<double, 2>, 6> cone;
        for (int i = 0; i < 6; ++i) cone[i] = {(1 + 2 * (i % 3)) * 0.3048 + g(get("cone_mm", 8) / 1000),
                                               (1 + 2 * (i / 3)) * 0.3048 + g(get("cone_mm", 8) / 1000)};
        const double gyro = 1 + g(get("gyro_pct", 0.3) / 100), dist = 1 + g(get("dist_pct", 0.4) / 100);
        const double bat = top * (vbat - sag - 1.0) / 8.45 * (1 + g(get("top_pct", 3) / 100));
        const double topl = 0.652 * bat, topr = 0.619 * bat, kf = (vbat - sag - 1.0) / 8.45;
        const double tau = std::max(0.01, tau0 * (1 + g(0.2))), delay = std::max(0.005, delay0 * (1 + g(0.4)));

        double ox = line[0].x, oy = line[0].y, oth = line[0].theta, vl = 0, vr = 0, tl = 0, tr = 0, t = 0, cm = 1e9, em = 0;
        int cw = 0;
        std::deque<std::array<double, 6>> q;
        std::deque<std::array<double, 3>> cq;                // wheel targets on their way through the dead time
        std::array<double, 6> seen{0, ox, oy, oth, 0, 0};
        double cv = 0, cwz = 0, no = U(rng) * 0.05, nc = U(rng) * 0.05, nf = 0;
        if (!rl.setPlan(line, ox, oy, oth)) { std::fprintf(stderr, "%s\n", rl.error().c_str()); return 1; }
        if (r == 0) std::printf("planned time %.2f s, length %.2f m\n", rl.plannedTime(), rl.length());
        const double dt = 0.001;
        double t_stop = -1;
        for (; t < 60; t += dt) {
            const double v = 0.5 * (vl + vr), w = (vr - vl) / (2 * B);
            if (t >= no) { q.push_back({t + delay, ox, oy, oth, v, w}); no += 1 / 18.5; }
            while (!q.empty() && q.front()[0] <= t) { seen = q.front(); q.pop_front(); }
            if (t >= nc) {
                rl.setBatteryVoltage(vbat - sag * (1 - std::exp(-t / 0.5)));
                const auto u = rl.computeVelocityCommands(seen[1], seen[2], seen[3], seen[4], seen[5], t - seen[0]);
                cv = u.linear.x; cwz = u.angular.z; nc += ctrl_dt;
                if (csv && r < 40) std::fprintf(csv, "%d,%.3f,%.4f,%.4f,%.4f,%.3f,%.3f,%.4f\n", r, t, x, y, th, v, w, rl.crossTrackError());
                if (rl.done() && t_stop < 0) t_stop = t;
            }
            if (t_stop >= 0 && t > t_stop + 0.5) break;
            if (t >= nf) {                                  // firmware, 100 Hz: desaturation at 0.95 of its model
                const double tl = cv - B * cwz, tr = cv + B * cwz;
                const double k = std::min({1.0, 0.95 * 0.652 * kf / std::max(std::fabs(tl), 1e-6),
                                                0.95 * 0.619 * kf / std::max(std::fabs(tr), 1e-6)});
                cq.push_back({t + dead, tl * k, tr * k}); nf += 0.01;
            }
            while (!cq.empty() && cq.front()[0] <= t) { tl = cq.front()[1]; tr = cq.front()[2]; cq.pop_front(); }
            vl = std::clamp(vl + (tl - vl) * dt / tau, -topl, topl);
            vr = std::clamp(vr + (tr - vr) * dt / tau, -topr, topr);
            const double vt = v * dist;
            x += vt * dt * std::cos(th); y += vt * dt * std::sin(th); th += w * dt;
            ox += v * dt * std::cos(oth); oy += v * dt * std::sin(oth); oth += w * gyro * dt;
            if (std::fmod(t, 0.005) < dt) {
                const double c = std::cos(th), s = std::sin(th);
                for (int i = 0; i < 6; ++i) {
                    const double dx = cone[i][0] - x, dy = cone[i][1] - y, px = c * dx + s * dy, py = -s * dx + c * dy;
                    const double d = std::min(boxDist(px, py, -0.126, 0.054, 0.083), boxDist(px, py, -0.042, 0.042, 0.100)) - rc;
                    if (d < cm) { cm = d; cw = i; }
                }
                em = std::max(em, std::fabs(rl.crossTrackError()));
            }
        }
        if (rl.aborted()) ++aborts; else T.push_back(t_stop);
        if (cm < 0) { ++hits; ++who[cw]; }
        C.push_back(cm); E.push_back(em);
        Eend.push_back(std::hypot(x, y)); Hend.push_back(std::fabs(std::remainder(th - line[0].theta, 2 * M_PI)) * 180 / M_PI);
    }
    if (csv) std::fclose(csv);
    auto pct = [](std::vector<double> v, double p) -> double { if (v.empty()) return NAN; std::sort(v.begin(), v.end()); return v[(size_t)(p * (v.size() - 1))]; };
    std::printf("time %.2f s (worst 5%%: %.2f) | cone clearance median %.1f, worst 5%% %.1f cm | HIT %.1f%% | aborts %d/%d | "
                "line error median %.1f, worst 5%% %.1f cm | end %.0f cm, %.0f deg (worst 5%%: %.0f, %.0f)\n",
                pct(T, 0.5), pct(T, 0.95), 100 * pct(C, 0.5), 100 * pct(C, 0.05), 100.0 * hits / runs, aborts, runs,
                100 * pct(E, 0.5), 100 * pct(E, 0.95), 100 * pct(Eend, 0.5), pct(Hend, 0.5), 100 * pct(Eend, 0.95), pct(Hend, 0.95));
    if (hits) std::printf("hits per cone (bottom L,M,R, top L,M,R): %d %d %d %d %d %d\n", who[0], who[1], who[2], who[3], who[4], who[5]);
    return 0;
}
