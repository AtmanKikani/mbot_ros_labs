#include "controllers/pure_pursuit_controller.hpp"
#include <rclcpp/rclcpp.hpp>
#include <algorithm>
#include <cmath>

namespace {
geometry_msgs::msg::Pose2D makePose(double x, double y, double th)
{
    geometry_msgs::msg::Pose2D p; p.x = x; p.y = y; p.theta = th; return p;
}
}  // namespace

bool PurePursuitController::applyMode(const std::string& m)
{
    if (m == "precise") {
        // Slow, gentle and predictable: stops and turns in place at corners sharper than ~70 deg, so odometry
        // and SLAM see clean straight lines and in-place turns. Wheels stay far from saturation.
        lookahead_distance = 0.25;  lookahead_time = 0.0;
        linear_speed = 0.25;        angular_speed_limit = 1.5;
        wheel_speed_max_left = 0.45; wheel_speed_max_right = 0.45;
        max_lateral_accel = 0.5;    corner_preview = true;   latency = 0.0;
        stop_turn_angle = 1.2;      rotate_in_place_angle = 1.4;  resume_angle = 0.2;
        max_lin_accel = 0.5;        max_lin_decel = 0.5;
        max_ang_accel = 3.0;        max_ang_decel = 3.0;
        goal_threshold = 0.02;      heading_threshold = 0.02;
        angular_gain = 2.0;
    } else if (m == "race") {
        // Rounds corners at the measured envelope (2026-12-13: wheel top speed L 0.652 / R 0.619 m/s at
        // 9.45 V loaded, x 0.92 margin). Only U-turns are stopped at. Braking 1 m/s^2 (3 m/s^2 verified
        // slip-free, but latency makes hard stops overshoot).
        lookahead_distance = 0.35;  lookahead_time = 0.7;  lookahead_min = 0.25;  lookahead_max = 0.45;
        linear_speed = 0.6;         angular_speed_limit = 3.0;
        wheel_speed_max_left = 0.60; wheel_speed_max_right = 0.57;
        max_lateral_accel = 1.5;    corner_preview = true;   latency = 0.1;
        stop_turn_angle = 2.0;      rotate_in_place_angle = 1.4;  resume_angle = 0.2;
        max_lin_accel = 1.0;        max_lin_decel = 1.0;
        max_ang_accel = 6.0;        max_ang_decel = 6.0;
        // Tolerances: 3 cm / 0.05 rad stopped 2.6 cm short and ~5 deg off on the robot (2026-12-13; the real
        // robot brakes faster than the sim and creeps in at min speed, so it stops at the tolerance edge).
        goal_threshold = 0.015;     heading_threshold = 0.02;
        angular_gain = 3.0;
    } else {
        return false;
    }
    mode = m;
    return true;
}

double PurePursuitController::currentLookahead() const
{
    if (lookahead_time <= 0.0) return lookahead_distance;
    return std::clamp(std::fabs(last_v_) * lookahead_time, lookahead_min, lookahead_max);
}

void PurePursuitController::setBatteryVoltage(double volts)
{
    if (volts < 6.0 || battery_v_ref <= battery_v_stall) { kv_ = 1.0; return; }
    kv_ = std::clamp((volts - battery_v_stall) / (battery_v_ref - battery_v_stall), 0.5, 1.0);
}

double PurePursuitController::speedLimitForCurvature(double kappa, const char** reason) const
{
    double v = linear_speed;
    const char* why = "cruise";
    auto cap = [&](double lim, const char* r) { if (lim < v) { v = lim; why = r; } };
    // Each wheel within its top speed: left wheel v (1 - B kappa), right wheel v (1 + B kappa)
    const double fl = std::fabs(1.0 - base_radius * kappa), fr = std::fabs(1.0 + base_radius * kappa);
    if (fl > 1e-6) cap(kv_ * wheel_speed_max_left / fl, "wheel_left");
    if (fr > 1e-6) cap(kv_ * wheel_speed_max_right / fr, "wheel_right");
    const double k = std::fabs(kappa);
    if (k > 1e-6) {
        cap(angular_speed_limit / k, "angular");
        cap(std::sqrt(max_lateral_accel / k), "lateral");
    }
    if (reason) *reason = why;
    return v;
}

// Brake ahead of rounded corners: a corner turning by phi is taken on an arc of curvature about
// 2 sin(phi/2) / L (pure pursuit with lookahead L), which allows speed v_c. The robot must be down to v_c
// about L before the vertex, where it starts turning: v <= sqrt(v_c^2 + 2 a_dec (d - L)).
double PurePursuitController::cornerSpeedCap(double x, double y) const
{
    double cap = linear_speed;
    if (!corner_preview) return cap;
    const double horizon = linear_speed * linear_speed / (2.0 * max_lin_decel) + lookahead_max + 0.5;
    double d = std::hypot(path_[seg_ + 1].x - x, path_[seg_ + 1].y - y);
    for (size_t k = seg_ + 1; k + 1 < path_.size() && d < horizon; ++k) {
        if (stop_[k]) break;                          // stop vertices: handled by the stop braking
        const double phi = std::fabs(turn_[k]);
        if (phi > 0.05) {
            // corner speed and lookahead depend on each other (adaptive lookahead): fixed-point iteration
            double vc = linear_speed, Lc = lookahead_distance;
            for (int i = 0; i < 6; ++i) {
                Lc = (lookahead_time > 0.0) ? std::clamp(vc * lookahead_time, lookahead_min, lookahead_max)
                                            : lookahead_distance;
                vc = speedLimitForCurvature(2.0 * std::sin(0.5 * phi) / Lc);
            }
            cap = std::min(cap, std::sqrt(vc * vc + 2.0 * max_lin_decel * std::max(0.0, d - Lc)));
        }
        d += std::hypot(path_[k + 1].x - path_[k].x, path_[k + 1].y - path_[k].y);
    }
    return cap;
}

void PurePursuitController::stop()
{
    if (state_ != State::IDLE) state_ = State::STOPPING;
}

void PurePursuitController::setPlan(
    const std::vector<geometry_msgs::msg::Pose2D>& waypoints,
    double current_x, double current_y, double current_theta)
{
    if (waypoints.empty()) return;
    const bool moving = state_ != State::IDLE;

    // Path = robot position, then the waypoints. Drop zero-length segments (repeated points).
    path_.clear();
    path_.push_back(makePose(current_x, current_y, 0.0));
    for (const auto& p : waypoints) {
        const auto& last = path_.back();
        if (std::hypot(p.x - last.x, p.y - last.y) > 1e-3) path_.push_back(p);
    }
    final_theta_ = waypoints.back().theta;
    seg_ = 0;

    // Stop vertices: the goal, and sharp turns (U-turns) that pure pursuit would otherwise cut short.
    stop_.assign(path_.size(), false);
    turn_.assign(path_.size(), 0.0);
    stop_.back() = true;
    for (size_t k = 1; k + 1 < path_.size(); ++k) {
        const double h_in  = std::atan2(path_[k].y - path_[k - 1].y, path_[k].x - path_[k - 1].x);
        const double h_out = std::atan2(path_[k + 1].y - path_[k].y, path_[k + 1].x - path_[k].x);
        turn_[k] = wrapToPi(h_out - h_in);
        stop_[k] = std::fabs(turn_[k]) > stop_turn_angle;
    }
    // A new plan while driving (replanning) continues at the current speed: restarting from 0 made the robot jolt at
    // every replan. The slew limits below still bound any change.
    if (!moving) last_v_ = last_w_ = 0.0;

    // Only one point left: we are already on the goal, just turn to its heading.
    state_ = (path_.size() < 2) ? State::ROTATE_TO_FINAL : State::TRACK;

    fine_ = reverse_ = false;
    if (fine_approach && std::isfinite(current_theta) && state_ == State::TRACK) {
        double length = 0.0;
        for (size_t k = 0; k + 1 < path_.size(); ++k) length += std::hypot(path_[k + 1].x - path_[k].x, path_[k + 1].y - path_[k].y);
        if (length < fine_distance) {
            // Pure pursuit can't remove a sideways error of 1-3 cm on an arc: face the point (or turn the back to it,
            // whichever is less turning), drive straight, then turn to the final heading.
            path_.erase(path_.begin() + 1, path_.end() - 1);
            stop_.assign(2, false); stop_.back() = true; turn_.assign(2, 0.0);
            fine_ = true;
            const double bearing = std::atan2(path_[1].y - current_y, path_[1].x - current_x);
            reverse_ = std::fabs(wrapToPi(bearing - current_theta)) > M_PI_2;
            state_ = State::ROTATE_IN_PLACE;
        }
    }
}

bool PurePursuitController::findLookaheadPoint(
    double x, double y, double& target_x, double& target_y)
{
    const double L = L_;

    // 1. Advance to the next segment once this one's end is inside the lookahead circle (the lookahead
    //    point is then beyond it) or the robot has passed the end. A stop vertex (U-turn) is only left once
    //    the robot has actually reached it. seg_ only moves forward, so a path that revisits earlier points
    //    (round trips, repeated loops) is followed in order.
    while (!onLastSegment()) {
        const auto& b = path_[seg_ + 1];
        const double along = alongTrackToSegmentEnd(x, y);
        const bool done = stop_[seg_ + 1] ? along < goal_threshold
                                          : (std::hypot(b.x - x, b.y - y) < L || along < 0.0);
        if (done) ++seg_;
        else break;
    }

    const auto& a = path_[seg_];
    const auto& b = path_[seg_ + 1];
    const double dx = b.x - a.x, dy = b.y - a.y;
    const double seg_len2 = dx * dx + dy * dy;

    // 2. Segment ends at a stop vertex (goal / U-turn) that is inside the circle: aim at the vertex itself.
    if (stop_[seg_ + 1] && std::hypot(b.x - x, b.y - y) <= L) {
        target_x = b.x; target_y = b.y;
        return true;
    }

    // 3. Circle-segment intersection: |a + t*d - robot| = L, take the forward root.
    const double fx = a.x - x, fy = a.y - y;
    const double qb = 2.0 * (fx * dx + fy * dy);
    const double qc = fx * fx + fy * fy - L * L;
    const double disc = qb * qb - 4.0 * seg_len2 * qc;
    if (disc >= 0.0) {
        const double t2 = (-qb + std::sqrt(disc)) / (2.0 * seg_len2);
        if (t2 >= 0.0 && t2 <= 1.0) {
            target_x = a.x + t2 * dx; target_y = a.y + t2 * dy;
            return false;
        }
    }

    // 4. No intersection: the robot is more than L from the segment. Aim at the closest point on it,
    //    moved L further along, so the robot rejoins the path heading the right way.
    const double t_proj = std::clamp(((x - a.x) * dx + (y - a.y) * dy) / seg_len2, 0.0, 1.0);
    const double t = std::min(1.0, t_proj + L / std::sqrt(seg_len2));
    target_x = a.x + t * dx; target_y = a.y + t * dy;
    return stop_[seg_ + 1] && t >= 1.0;
}

double PurePursuitController::alongTrackToSegmentEnd(double x, double y) const
{
    const auto& a = path_[seg_];
    const auto& b = path_[seg_ + 1];
    const double len = std::hypot(b.x - a.x, b.y - a.y);
    return ((b.x - x) * (b.x - a.x) + (b.y - y) * (b.y - a.y)) / len;
}

// Distance still to drive before the robot must stop (next stop vertex), for the braking profile.
double PurePursuitController::remainingPathLength(double x, double y) const
{
    if (stop_[seg_ + 1]) return std::max(0.0, alongTrackToSegmentEnd(x, y));
    double d = std::hypot(path_[seg_ + 1].x - x, path_[seg_ + 1].y - y);
    for (size_t i = seg_ + 1; i + 1 < path_.size(); ++i) {
        d += std::hypot(path_[i + 1].x - path_[i].x, path_[i + 1].y - path_[i].y);
        if (stop_[i + 1]) break;
    }
    return d;
}

// P control for in-place rotations, capped so we can brake within the remaining angle.
double PurePursuitController::rotateCommand(double error) const
{
    double w = angular_gain * error;
    w = std::copysign(std::min(std::fabs(w), std::sqrt(2.0 * max_ang_decel * std::fabs(error))), w);
    if (std::fabs(w) < min_angular_speed) w = std::copysign(min_angular_speed, error);
    return w;
}

geometry_msgs::msg::Twist PurePursuitController::computeVelocityCommands(double x, double y, double theta)
{
    geometry_msgs::msg::Twist cmd;
    if (state_ == State::IDLE) {
        last_v_ = last_w_ = 0.0;
        return cmd;
    }
    if (state_ == State::STOPPING && std::fabs(last_v_) < 1e-3 && std::fabs(last_w_) < 1e-3) {
        state_ = State::IDLE;
        limit_reason_ = "idle";
        last_v_ = last_w_ = 0.0;
        return cmd;
    }

    // Latency compensation: act on where the robot will be when this command takes effect.
    if (latency > 0.0) {
        const double th_mid = theta + 0.5 * last_w_ * latency;
        x += last_v_ * latency * std::cos(th_mid);
        y += last_v_ * latency * std::sin(th_mid);
        theta = wrapToPi(theta + last_w_ * latency);
    }
    L_ = currentLookahead();

    double v = 0.0, w = 0.0;
    limit_reason_ = "turn";

    if (state_ == State::TRACK || state_ == State::ROTATE_IN_PLACE) {
        // Arrived: along-track distance to the goal (not Euclidean), so a small sideways offset can't stop
        // us from finishing and an overshoot ends the plan instead of making the robot turn back.
        if (onLastSegment() && alongTrackToSegmentEnd(x, y) < (fine_ ? 0.5 * goal_threshold : goal_threshold)) {
            state_ = State::ROTATE_TO_FINAL;
        } else {
            double lx, ly;
            findLookaheadPoint(x, y, lx, ly);
            // Lookahead point in the robot frame
            const double dx = lx - x, dy = ly - y;
            const double front = reverse_ ? theta + M_PI : theta;   // the end of the robot that leads
            const double xr =  std::cos(front) * dx + std::sin(front) * dy;
            const double yr = -std::sin(front) * dx + std::cos(front) * dy;
            double alpha = std::atan2(yr, xr);         // bearing of the lookahead point
            const double Ld = std::hypot(xr, yr);
            // Small correction: hold the direction of the line. The bearing to a point 1-3 cm away is mostly pose noise.
            if (fine_) alpha = wrapToPi(std::atan2(path_[1].y - path_[0].y, path_[1].x - path_[0].x) - front);

            if (state_ == State::TRACK && std::fabs(alpha) > rotate_in_place_angle) state_ = State::ROTATE_IN_PLACE;
            if (state_ == State::ROTATE_IN_PLACE && std::fabs(alpha) < (fine_ ? 0.05 : resume_angle))  state_ = State::TRACK;

            if (state_ == State::ROTATE_IN_PLACE) {
                w = rotateCommand(alpha);
            } else {
                // Arc through the robot and the lookahead point: curvature = 2 sin(alpha) / Ld.
                // Ld is floored so the curvature doesn't blow up when the goal is very close.
                const double kappa = 2.0 * std::sin(alpha) / (fine_ ? L_ : std::max(Ld, 0.5 * L_));
                // Regulation: slow down rather than clip w, so the robot stays on the arc.
                v = speedLimitForCurvature(kappa, &limit_reason_);
                const double vc = cornerSpeedCap(x, y);
                if (vc < v) { v = vc; limit_reason_ = "corner"; }
                // Braking profile: reach min speed where the stop tolerance begins, so we don't coast past.
                const double vb = std::sqrt(2.0 * max_lin_decel *
                                            std::max(0.0, remainingPathLength(x, y) - goal_threshold));
                if (vb < v) { v = vb; limit_reason_ = "stop"; }
                v = std::max(v, min_linear_speed);
                if (fine_) v = min_linear_speed;   // faster would overshoot by more than the correction (0.16 s lag)
                w = v * kappa;
                if (reverse_) v = -v;
            }
        }
    }

    if (state_ == State::ROTATE_TO_FINAL) {
        v = 0.0;
        const double err = wrapToPi(final_theta_ - theta);
        if (std::fabs(err) < heading_threshold) {
            state_ = State::IDLE;
            limit_reason_ = "idle";
            w = 0.0;
            RCLCPP_INFO(rclcpp::get_logger("pure_pursuit_controller"), "Plan complete");
        } else {
            w = rotateCommand(err);
        }
    }

    v = std::clamp(v, -linear_speed, linear_speed);
    w = std::clamp(w, -angular_speed_limit, angular_speed_limit);

    // Acceleration and braking limits (same as RTR: a hard stop from speed tips the robot over).
    auto slew = [](double target, double last, double up, double down) {
        const bool speeding_up = std::fabs(target) > std::fabs(last) && target * last >= 0.0;
        const double step = speeding_up ? up : down;
        return std::clamp(target, last - step, last + step);
    };
    const double w_target = w;
    w = slew(w, last_w_, max_ang_accel * dt_, max_ang_decel * dt_);
    // If the angular slew limit clipped w while tracking, slow down by the same ratio so the robot stays on
    // the arc (curvature w/v unchanged) instead of running wide past a corner.
    if (state_ == State::TRACK && std::fabs(w) < std::fabs(w_target) && w * w_target > 0.0)
        v *= w / w_target;
    v = slew(v, last_v_, max_lin_accel * dt_, max_lin_decel * dt_);
    last_v_ = v;
    last_w_ = w;

    cmd.linear.x  = v;
    cmd.angular.z = w;
    return cmd;
}
