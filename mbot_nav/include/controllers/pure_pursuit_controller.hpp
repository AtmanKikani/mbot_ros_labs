#pragma once

#include <geometry_msgs/msg/twist.hpp>
#include <geometry_msgs/msg/pose2_d.hpp>
#include <limits>
#include <string>
#include <vector>
#include "utils.hpp"

// Regulated pure pursuit: geometric path tracker with speed regulation.
// Call computeVelocityCommands() at ~20 Hz. All waypoints are in the world frame.
//
// The path is the polyline robot-start -> wp1 -> ... -> wpN. Each tick the robot steers along the circular
// arc through the "lookahead point", the point on the path a lookahead distance ahead of it. Only the last
// waypoint's theta is used (final heading).
//
// Speed regulation (2026-12-13), each a cap on the forward speed v for the arc curvature kappa:
//   - wheel envelope: v * |1 -/+ B*kappa| <= measured top speed of the left / right wheel (the outer wheel
//     of a turn sets the limit; on our robot the right wheel is the weaker one);
//   - angular speed limit and lateral acceleration limit: v <= sqrt(a_lat / |kappa|);
//   - corner preview: braking ahead of a corner so the robot enters it at the speed the corner allows;
//   - braking to stop vertices (goal, sharp turns) within the deceleration limit.
// Modes: "precise" (slow, gentle, stops and turns in place at corners: odometry and SLAM friendly) and
// "race" (rounds corners at the measured envelope). applyMode() sets the defaults; any field can be
// overridden afterwards.
class PurePursuitController
{
public:
    PurePursuitController() { applyMode("precise"); }

    // Set every tunable to the defaults of a mode: "precise" or "race". Returns false for an unknown mode.
    bool applyMode(const std::string& mode);

    // Load the full path. The robot's current position becomes the start of the first segment. A plan that arrives
    // while driving keeps the current speed. current_theta is only needed for fine_approach.
    void setPlan(const std::vector<geometry_msgs::msg::Pose2D>& waypoints,
                 double current_x, double current_y,
                 double current_theta = std::numeric_limits<double>::quiet_NaN());

    // Drop the plan and brake to a stop within the deceleration limit.
    void stop();
    // Tell the controller what was really commanded when something downstream (safety layer) changed it, so that
    // speeding up again starts from there.
    void setLastCommand(double v, double w) { last_v_ = v; last_w_ = w; }

    // Compute cmd_vel toward the lookahead point. Returns zero twist when there is no active plan.
    geometry_msgs::msg::Twist computeVelocityCommands(double x, double y, double theta);

    bool done() const { return state_ == State::IDLE; }
    // Which regulation set the forward speed on the last tick (for logs and tuning).
    const char* limitReason() const { return limit_reason_; }
    double lookahead() const { return L_; }

    // ---- tunables (applyMode sets them; controller_node exposes them as parameters) ----
    std::string mode;
    double lookahead_distance  = 0.3;   // m: fixed lookahead, used when lookahead_time == 0
    double lookahead_time      = 0.0;   // s: adaptive lookahead L = clamp(|v| * time, min, max)
    double lookahead_min       = 0.2;   // m
    double lookahead_max       = 0.5;   // m
    double linear_speed        = 0.25;  // m/s: cruise (maximum) forward speed
    double angular_speed_limit = 1.5;   // rad/s
    double base_radius         = 0.08695; // m: half the wheel separation (firmware DIFF_BASE_RADIUS)
    double wheel_speed_max_left  = 0.5; // m/s: top commanded speed of each wheel at battery_v_ref
    double wheel_speed_max_right = 0.5; // m/s  (measured top x margin)
    double battery_v_ref   = 9.45;      // V: voltage the wheel limits were measured at (loaded)
    double battery_v_stall = 1.0;       // V: firmware wheel_desat model, top speed ~ (V - v_stall)
    double max_lateral_accel   = 0.5;   // m/s^2
    bool   corner_preview      = true;  // brake ahead of corners that are rounded (not stop vertices)
    double latency             = 0.0;   // s: predict the pose this far ahead (odometry + actuation lag)
    double goal_threshold      = 0.02;  // m: along-track distance to the goal that counts as arrived
    double heading_threshold   = 0.02;  // rad: final heading tolerance
    double angular_gain        = 2.0;   // P gain for in-place rotations (start, stop vertices, final heading)
    double rotate_in_place_angle = 1.4; // rad: lookahead point further off the nose -> stop and turn in place
    double resume_angle        = 0.2;   // rad: ... and resume tracking once it is within this
    double stop_turn_angle     = 2.0;   // rad: vertices turning more than this are driven into and turned on
                                        //      in place instead of being rounded off
    double max_lin_accel       = 0.5;   // m/s^2
    double max_lin_decel       = 0.5;   // m/s^2
    double max_ang_accel       = 3.0;   // rad/s^2
    double max_ang_decel       = 3.0;   // rad/s^2
    double min_linear_speed    = 0.04;  // m/s: floor so the robot doesn't stall short of the goal (deadband)
    double min_angular_speed   = 0.15;  // rad/s: same for in-place rotations
    bool   fine_approach       = false; // a plan shorter than fine_distance is a small correction: turn to face it
    double fine_distance       = 0.12;  // m  first, and reverse instead when the goal is behind the robot

    // Battery voltage (filtered by the caller). The wheel limits shrink with it, as the firmware's model
    // does; they never grow above the measured values. Readings below 6 V are ignored (USB-powered / no data).
    void setBatteryVoltage(double volts);
    double wheelLimitScale() const { return kv_; }

    // Speed cap for an arc of curvature kappa: wheel envelope, angular limit, lateral acceleration.
    double speedLimitForCurvature(double kappa, const char** reason = nullptr) const;

private:
    enum class State { IDLE, ROTATE_IN_PLACE, TRACK, ROTATE_TO_FINAL, STOPPING };
    State state_{State::IDLE};

    std::vector<geometry_msgs::msg::Pose2D> path_;  // path_[0] = robot position when the plan arrived
    std::vector<bool> stop_;                        // stop_[k]: robot must reach vertex k (goal or sharp turn)
    std::vector<double> turn_;                      // turn_[k]: heading change at vertex k (rad)
    size_t seg_{0};                                 // current segment: path_[seg_] -> path_[seg_ + 1]
    double final_theta_{0.0};
    double last_v_{0.0}, last_w_{0.0};
    bool fine_{false}, reverse_{false};             // this plan is a small correction / is driven backwards
    double L_{0.3};                                 // lookahead used this tick
    const char* limit_reason_{"idle"};
    double kv_{1.0};                                // battery scale of the wheel limits

    static constexpr double dt_ = 0.05;  // 50 ms control period (controller_node timer)

    double currentLookahead() const;
    bool findLookaheadPoint(double x, double y, double& lx, double& ly);
    double remainingPathLength(double x, double y) const;   // to the next stop vertex
    double alongTrackToSegmentEnd(double x, double y) const;
    double cornerSpeedCap(double x, double y) const;        // corner preview braking cap
    double rotateCommand(double error) const;
    bool onLastSegment() const { return seg_ + 2 >= path_.size(); }
};
