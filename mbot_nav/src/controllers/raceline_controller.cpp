#include "controllers/raceline_controller.hpp"
#include "utils.hpp"
#include <algorithm>
#include <cmath>

void RacelineController::setBatteryVoltage(double volts)
{
    if (volts < 6.0) return;
    kv_ = std::clamp((volts - battery_v_stall) / (battery_v_ref - battery_v_stall), 0.5, 1.25);
}

double RacelineController::speedLimit(double kappa) const
{
    const double k = std::max(std::fabs(kappa), 1e-6);
    const double vl = margin * kv_ * wheel_top_left  / std::max(std::fabs(1.0 - base_radius * kappa), 1e-6);
    const double vr = margin * kv_ * wheel_top_right / std::max(std::fabs(1.0 + base_radius * kappa), 1e-6);
    return speed_scale * std::min({vl, vr, std::sqrt(max_lateral_accel / k), max_yaw_rate / k});
}

double RacelineController::at(const std::vector<double>& f, double s) const
{
    if (s <= 0.0) return f.front();
    if (s >= s_.back()) return f.back();
    const size_t j = std::upper_bound(s_.begin(), s_.end(), s) - s_.begin();
    const double t = (s - s_[j - 1]) / (s_[j] - s_[j - 1]);
    return f[j - 1] + t * (f[j] - f[j - 1]);
}

bool RacelineController::setPlan(const std::vector<geometry_msgs::msg::Pose2D>& line, double x, double y, double theta)
{
    active_ = aborted_ = turning_ = false;
    turn_ticks_ = 0;
    const size_t n = line.size();
    if (n < 20) { error_ = "not a dense line (use raceline_publisher)"; return false; }
    x_.assign(n, 0); y_ = th_ = s_ = k_ = v_ = x_;
    for (size_t i = 0; i < n; ++i) {
        x_[i] = line[i].x; y_[i] = line[i].y;
        th_[i] = i ? th_[i - 1] + wrapToPi(line[i].theta - th_[i - 1]) : line[i].theta;
        s_[i] = i ? s_[i - 1] + std::hypot(x_[i] - x_[i - 1], y_[i] - y_[i - 1]) : 0.0;
        if (i && (s_[i] - s_[i - 1] < 1e-4 || s_[i] - s_[i - 1] > 0.05)) {
            error_ = "line points must be 0.1 mm to 5 cm apart"; return false;
        }
    }
    if (std::hypot(x - x_[0], y - y_[0]) > start_tolerance || std::fabs(wrapToPi(theta - th_[0])) > 0.175) {
        error_ = "robot is not at the start of the line: place it and call /reset_odometry"; return false;
    }
    for (size_t i = 0; i < n; ++i) {
        const size_t a = i ? i - 1 : 0, b = std::min(i + 1, n - 1);
        k_[i] = (th_[b] - th_[a]) / (s_[b] - s_[a]);
    }
    for (size_t i = 0; i < n; ++i) {
        const size_t a = i ? i - 1 : 0, b = std::min(i + 1, n - 1);
        const double dk = std::fabs(k_[b] - k_[a]) / (s_[b] - s_[a]);
        v_[i] = std::min(speedLimit(k_[i]), speed_scale * std::sqrt(max_yaw_accel / std::max(dk, 1e-6)));
    }
    v_[0] = v_[n - 1] = 0.0;
    for (size_t i = 1; i < n; ++i)
        v_[i] = std::min(v_[i], std::sqrt(v_[i - 1] * v_[i - 1] + 2 * max_accel * (s_[i] - s_[i - 1])));
    for (size_t i = n - 1; i-- > 0;)
        v_[i] = std::min(v_[i], std::sqrt(v_[i + 1] * v_[i + 1] + 2 * max_decel * (s_[i + 1] - s_[i])));
    planned_time_ = 0.0;
    for (size_t i = 1; i < n; ++i) planned_time_ += 2 * (s_[i] - s_[i - 1]) / std::max(v_[i] + v_[i - 1], 1e-3);
    i_ = 0; s_now_ = ey_ = ey_max_ = last_v_ = last_w_ = 0.0;
    active_ = true;
    return true;
}

geometry_msgs::msg::Twist RacelineController::computeVelocityCommands(
    double x, double y, double theta, double v_meas, double w_meas, double pose_age)
{
    geometry_msgs::msg::Twist cmd;
    if (!active_) return cmd;
    if (pose_age > 0.3) { active_ = false; aborted_ = true; error_ = "no fresh /odom"; return cmd; }

    // Where the robot is now: the pose is already a little old.
    const double T = pose_age + pose_latency;
    const double thm = theta + 0.5 * w_meas * T;
    x += v_meas * T * std::cos(thm); y += v_meas * T * std::sin(thm); theta += w_meas * T;

    // Final turn in place, braking so it stops on the heading; gives up after 1.5 s.
    if (turning_) {
        const double e = wrapToPi(th_.back() - theta);
        if (std::fabs(e) < end_heading_tolerance || ++turn_ticks_ > 30) { active_ = false; return cmd; }
        const double w = std::clamp(std::min(4.0 * std::fabs(e), std::sqrt(2 * 6.0 * std::fabs(e))), 0.25, end_turn_rate);
        last_w_ = std::copysign(std::min(w, std::fabs(last_w_) + max_yaw_accel * dt_), e);
        cmd.angular.z = last_w_;
        return cmd;
    }

    // Closest point of the line, searching forward only (the line passes near itself at Start).
    size_t best = i_; double bd = 1e9;
    for (size_t j = i_; j < s_.size() && s_[j] < s_[i_] + 0.25; ++j) {
        const double d = std::hypot(x - x_[j], y - y_[j]);
        if (d < bd) { bd = d; best = j; }
    }
    i_ = best;
    const double c = std::cos(th_[i_]), s = std::sin(th_[i_]);
    s_now_ = std::clamp(s_[i_] + (x - x_[i_]) * c + (y - y_[i_]) * s, 0.0, s_.back());
    ey_ = -(x - x_[i_]) * s + (y - y_[i_]) * c;                  // + = left of the line
    ey_max_ = std::max(ey_max_, std::fabs(ey_));
    if (std::fabs(ey_) > abort_error) { active_ = false; aborted_ = true; error_ = "too far from the line"; return cmd; }

    // Finish: the wheels still roll for about wheel_lag after a zero command.
    if (s_.back() - s_now_ < std::max(0.01, v_meas * wheel_lag)) { turning_ = true; return cmd; }

    const double eth = wrapToPi(theta - at(th_, s_now_));
    const double ahead = s_now_ + std::max(v_meas, 0.0) * wheel_lag;
    const double L = tracking_length;
    double kappa = at(k_, ahead) - ey_ / (L * L) - 1.6 * std::sin(eth) / L;
    kappa = std::clamp(kappa, -18.0, 18.0);

    // One tick ahead as well, so the launch (v_ref = 0 at s = 0) gets going and braking isn't late.
    double v = at(v_, ahead + 0.5 * dt_ * std::max(last_v_, 0.0));
    v = std::min(std::max(v, 0.06), speedLimit(kappa));
    v = std::clamp(v, last_v_ - 2.0 * max_decel * dt_, last_v_ + max_accel * dt_);
    last_v_ = v;
    last_w_ = std::clamp(v * kappa, -max_yaw_rate, max_yaw_rate);
    cmd.linear.x = v;
    cmd.angular.z = last_w_;
    return cmd;
}
