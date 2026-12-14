// Offline simulation of the regulated pure pursuit controller with the measured MBot drive model.
//
//   ros2 run mbot_nav controller_sim path=event1 mode=precise
//   ros2 run mbot_nav controller_sim path=event1 mode=race tau=0.25 csv=/tmp/race.csv
//   ros2 run mbot_nav controller_sim path=event1 mode=race lookahead_time=0.9 wheel_speed_max_right=0.55
//
// Robot model (measured 2026-12-13, ~/mbot_firmware_ros/MOTOR_MODEL.md):
//   - firmware wheel desaturation: both wheel targets scaled so each stays within 0.95 x its top speed;
//   - wheel physical top speed L 0.652 / R 0.619 m/s at 9.45 V loaded, scaled (V - 1) / (9.45 - 1);
//   - first-order wheel lag tau (default 0.1 s: fitted 0.07 s on the 2026-12-13 drive check, rounded up);
//   - right wheel ground speed 0.42% below its encoder speed: the robot curves right ~1.4 deg/m open loop;
//   - /odom as the firmware publishes it: gyro heading (true), wheel-encoder distance; odom_hz with odom_delay.
// The controller code is the real one (20 Hz). Output: time, path error, cone clearance (event1), final error.
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <array>
#include <deque>
#include <map>
#include <string>
#include <vector>
#include <rclcpp/rclcpp.hpp>
#include "controllers/pure_pursuit_controller.hpp"

using geometry_msgs::msg::Pose2D;

static Pose2D P(double x, double y, double th) { Pose2D p; p.x = x; p.y = y; p.theta = th; return p; }

static double segDist(double px, double py, const Pose2D& a, const Pose2D& b)
{
    const double dx = b.x - a.x, dy = b.y - a.y, l2 = dx * dx + dy * dy;
    double t = l2 > 0 ? ((px - a.x) * dx + (py - a.y) * dy) / l2 : 0.0;
    t = std::fmin(1.0, std::fmax(0.0, t));
    return std::hypot(px - a.x - t * dx, py - a.y - t * dy);
}

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    std::map<std::string, std::string> kv;
    for (int i = 1; i < argc; ++i) {
        std::string s = argv[i];
        auto e = s.find('=');
        if (e != std::string::npos) kv[s.substr(0, e)] = s.substr(e + 1);
    }
    auto get = [&](const std::string& k, double d) { return kv.count(k) ? std::atof(kv[k].c_str()) : d; };
    const std::string path_name = kv.count("path") ? kv["path"] : "event1";
    const std::string mode = kv.count("mode") ? kv["mode"] : "precise";
    const int loops = (int)get("loops", 1);
    const double tau = get("tau", 0.1), odom_hz = get("odom_hz", 18.0), odom_delay = get("odom_delay", 0.03);
    const double vbat = get("vbat", 9.45), mism = get("mism", 0.0042), final_deg = get("final_theta_deg", 0.0);
    const double B = 0.08695;

    PurePursuitController pp;
    if (!pp.applyMode(mode)) { std::fprintf(stderr, "unknown mode %s\n", mode.c_str()); return 1; }
    std::map<std::string, double*> fields = {
        {"lookahead", &pp.lookahead_distance}, {"lookahead_time", &pp.lookahead_time},
        {"lookahead_min", &pp.lookahead_min}, {"lookahead_max", &pp.lookahead_max},
        {"max_linear_vel", &pp.linear_speed}, {"max_angular_vel", &pp.angular_speed_limit},
        {"wheel_speed_max_left", &pp.wheel_speed_max_left}, {"wheel_speed_max_right", &pp.wheel_speed_max_right},
        {"max_lateral_accel", &pp.max_lateral_accel}, {"latency", &pp.latency},
        {"stop_turn_angle", &pp.stop_turn_angle}, {"max_linear_accel", &pp.max_lin_accel},
        {"max_linear_decel", &pp.max_lin_decel}, {"max_angular_accel", &pp.max_ang_accel},
        {"max_angular_decel", &pp.max_ang_decel}, {"kp_angular", &pp.angular_gain},
        {"goal_threshold", &pp.goal_threshold}, {"heading_threshold", &pp.heading_threshold},
        {"battery_v_ref", &pp.battery_v_ref}, {"min_linear_speed", &pp.min_linear_speed}};
    for (auto& f : fields) if (kv.count(f.first)) *f.second = std::atof(kv[f.first].c_str());
    if ((int)get("battery_aware", 1)) pp.setBatteryVoltage(vbat);
    if (kv.count("corner_preview")) pp.corner_preview = kv["corner_preview"] != "0" && kv["corner_preview"] != "false";

    // Path
    std::vector<Pose2D> wps;
    std::vector<std::pair<double, double>> cones;
    if (path_name == "event1") {
        const double ft = 0.3048;
        const std::vector<std::pair<double, double>> pts = {{2, 0}, {2, 2}, {4, 2}, {4, 0}, {6, 0}, {6, 4}, {0, 4}, {0, 0}};
        double px = 0, py = 0;
        for (int l = 0; l < loops; ++l)
            for (auto& p : pts) { wps.push_back(P(p.first * ft, p.second * ft, std::atan2(p.second * ft - py, p.first * ft - px))); px = p.first * ft; py = p.second * ft; }
        for (double cx : {1.0, 3.0, 5.0}) for (double cy : {1.0, 3.0}) cones.push_back({cx * ft, cy * ft});
    } else if (path_name == "square") {
        for (int l = 0; l < loops; ++l) { wps.push_back(P(1, 0, 0)); wps.push_back(P(1, 1, M_PI_2)); wps.push_back(P(0, 1, M_PI)); wps.push_back(P(0, 0, -M_PI_2)); }
    } else { std::fprintf(stderr, "path must be event1 or square\n"); return 1; }
    wps.back().theta = final_deg * M_PI / 180.0;
    std::vector<Pose2D> poly = {P(0, 0, 0)};
    poly.insert(poly.end(), wps.begin(), wps.end());

    // Simulation state (truth)
    double x = 0, y = 0, th = 0, vl = 0, vr = 0;          // vl, vr: wheel (encoder) speeds, m/s
    double ox = 0, oy = 0;                                 // odometry position (encoder distance, true heading)
    const double kv_bat = (vbat - 1.0) / (9.45 - 1.0);
    const double top_l = 0.652 * kv_bat, top_r = 0.619 * kv_bat;
    std::deque<std::pair<double, std::array<double, 3>>> odom_q;
    std::array<double, 3> odom_seen{0, 0, 0};
    double cmd_v = 0, cmd_w = 0, t = 0;
    const double dt = 0.001;
    double next_ctrl = 0, next_odom = 0, next_fw = 0, tl = 0, tr = 0;
    double xt_max = 0, xt_sq = 0, cone_min = 1e9, desat_time = 0, v_peak = 0;
    long n = 0;
    bool planned = false;
    FILE* csv = kv.count("csv") ? std::fopen(kv["csv"].c_str(), "w") : nullptr;
    if (csv) std::fprintf(csv, "t,x,y,th,odom_x,odom_y,cmd_v,cmd_w,vl,vr,lookahead,limit\n");

    const double t_max = 300;
    for (; t < t_max; t += dt) {
        if (t >= next_odom) {                               // firmware publishes /odom
            odom_q.push_back({t + odom_delay, {ox, oy, th}});
            next_odom += 1.0 / odom_hz;
        }
        while (!odom_q.empty() && odom_q.front().first <= t) { odom_seen = odom_q.front().second; odom_q.pop_front(); }
        if (t >= next_ctrl) {                               // controller_node timer, 20 Hz
            if (!planned) { pp.setPlan(wps, odom_seen[0], odom_seen[1]); planned = true; }
            auto c = pp.computeVelocityCommands(odom_seen[0], odom_seen[1], odom_seen[2]);
            cmd_v = c.linear.x; cmd_w = c.angular.z;
            if (csv) std::fprintf(csv, "%.3f,%.4f,%.4f,%.4f,%.4f,%.4f,%.3f,%.3f,%.3f,%.3f,%.3f,%s\n", t, x, y, th,
                                  ox, oy, cmd_v, cmd_w, vl, vr, pp.lookahead(), pp.limitReason());
            if (pp.done() && t > 0.5) break;
            next_ctrl += 0.05;
        }
        if (t >= next_fw) {                                 // firmware 100 Hz: wheel targets with desaturation
            tl = cmd_v - B * cmd_w; tr = cmd_v + B * cmd_w;
            double k = 1.0;
            if (std::fabs(tl) > 0.95 * top_l) k = std::fmin(k, 0.95 * top_l / std::fabs(tl));
            if (std::fabs(tr) > 0.95 * top_r) k = std::fmin(k, 0.95 * top_r / std::fabs(tr));
            if (k < 1.0) desat_time += 0.01;
            tl *= k; tr *= k;
            next_fw += 0.01;
        }
        vl += (tl - vl) * dt / tau;  vr += (tr - vr) * dt / tau;
        vl = std::fmax(-top_l, std::fmin(top_l, vl));  vr = std::fmax(-top_r, std::fmin(top_r, vr));
        const double vr_g = vr * (1.0 - mism);
        const double v = 0.5 * (vl + vr_g), w = (vr_g - vl) / (2 * B);
        x += v * dt * std::cos(th + 0.5 * w * dt); y += v * dt * std::sin(th + 0.5 * w * dt);
        const double vo = 0.5 * (vl + vr);
        ox += vo * dt * std::cos(th + 0.5 * w * dt); oy += vo * dt * std::sin(th + 0.5 * w * dt);
        th = std::remainder(th + w * dt, 2 * M_PI);
        double d = 1e9;
        for (size_t i = 0; i + 1 < poly.size(); ++i) d = std::fmin(d, segDist(x, y, poly[i], poly[i + 1]));
        xt_max = std::fmax(xt_max, d); xt_sq += d * d; ++n;
        for (auto& c : cones) cone_min = std::fmin(cone_min, std::hypot(x - c.first, y - c.second));
        v_peak = std::fmax(v_peak, v);
    }
    if (csv) std::fclose(csv);
    const auto& g = wps.back();
    const double herr = std::remainder(th - g.theta, 2 * M_PI) * 180 / M_PI;
    std::printf("%-6s %-7s loops %d tau %.2f vbat %.2f | time %6.1f s%s | peak %.2f m/s | path err max %5.1f cm rms %4.1f cm"
                " | cone clearance %s | end err %4.1f cm %+5.1f deg (odom says %4.1f cm) | desat %.1f s\n",
                path_name.c_str(), mode.c_str(), loops, tau, vbat, t, t >= t_max ? " TIMEOUT" : "", v_peak, xt_max * 100,
                std::sqrt(xt_sq / std::max(1L, n)) * 100,
                cones.empty() ? "n/a" : (std::to_string((int)std::lround(cone_min * 100)) + " cm").c_str(),
                std::hypot(x - g.x, y - g.y) * 100, herr, std::hypot(ox - g.x, oy - g.y) * 100, desat_time);
    rclcpp::shutdown();
    return 0;
}
