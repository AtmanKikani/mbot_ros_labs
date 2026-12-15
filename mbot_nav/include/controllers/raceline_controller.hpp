#pragma once

#include <geometry_msgs/msg/pose2_d.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <string>
#include <vector>

// Tracks a dense, smooth, pre-planned line (scripts/event1_raceline.py) at the wheels' limits.
//
// Pure pursuit steers at a point ahead, so it cuts corners (up to ~9 cm in race mode). This controller knows the
// line's curvature: it commands that curvature directly (feedforward, read slightly ahead to cover the wheel lag)
// and corrects the sideways and heading error on top. The speed profile is computed when the plan arrives, from the
// battery voltage at that moment, and capped again every tick for the curvature actually commanded.
class RacelineController
{
public:
    // ---- tunables (exposed by controller_node as race_*) ----
    double base_radius = 0.08695;       // m
    double wheel_top_left  = 0.652;     // m/s: measured wheel top speed at battery_v_ref
    double wheel_top_right = 0.619;
    double margin = 0.92;               // fraction of the top speed used (the firmware limits at 0.95)
    double battery_v_ref = 9.45, battery_v_stall = 1.0;   // V (firmware wheel_desat model)
    double speed_scale = 1.0;           // slows the whole run: 0.6 for a first try
    double max_accel = 1.5, max_decel = 1.5;              // m/s^2
    double max_lateral_accel = 1.5;     // m/s^2
    double max_yaw_accel = 12.0;        // rad/s^2
    double max_yaw_rate = 3.5;          // rad/s (the gyro clips at 4.36)
    double tracking_length = 0.15;      // m: distance over which errors are corrected; shorter = stiffer
    double pose_latency = 0.05;         // s: age of a pose when it is received
    double wheel_lag = 0.08;            // s: command -> wheel speed
    double abort_error = 0.10;          // m: stop if further than this from the line
    double end_heading_tolerance = 0.05;  // rad: after the line, turn in place to its final heading
    double end_turn_rate = 2.5;         // rad/s: limit for that turn
    double start_tolerance = 0.05;      // m, and 10 deg: refuse to start elsewhere

    // Returns false, with the reason in error(), when the plan can't be driven from this pose.
    bool setPlan(const std::vector<geometry_msgs::msg::Pose2D>& line, double x, double y, double theta);

    // Pose, measured speeds and seconds since that pose was received.
    geometry_msgs::msg::Twist computeVelocityCommands(double x, double y, double theta, double v_meas, double w_meas,
                                                      double pose_age);

    void setBatteryVoltage(double volts);
    void stop() { active_ = false; }
    bool turning() const { return active_ && turning_; }
    bool done() const { return !active_; }
    bool aborted() const { return aborted_; }
    const std::string& error() const { return error_; }
    double plannedTime() const { return planned_time_; }
    double crossTrackError() const { return ey_; }
    double maxCrossTrackError() const { return ey_max_; }
    double progress() const { return s_.empty() ? 0.0 : s_now_; }
    double length() const { return s_.empty() ? 0.0 : s_.back(); }

private:
    std::vector<double> x_, y_, th_, s_, k_, v_;
    size_t i_{0};
    double s_now_{0}, ey_{0}, ey_max_{0}, kv_{1.0}, planned_time_{0}, last_v_{0}, last_w_{0};
    int turn_ticks_{0};
    bool active_{false}, aborted_{false}, turning_{false};
    std::string error_;

    double speedLimit(double kappa) const;
    double at(const std::vector<double>& f, double s) const;
    static constexpr double dt_ = 0.05;
};
