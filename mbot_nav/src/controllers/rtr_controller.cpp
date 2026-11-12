#include "controllers/rtr_controller.hpp"
#include <rclcpp/rclcpp.hpp>
#include <algorithm>  // std::clamp

void RTRController::setPlan(const std::vector<geometry_msgs::msg::Pose2D>& waypoints,
                            double current_x, double current_y)
{
    if (waypoints.empty()) return;

    goal_queue_.clear();
    for (const auto& p : waypoints) goal_queue_.push_back(p);

    // Skip waypoints already within reach
    while (!goal_queue_.empty()) {
        const auto& front = goal_queue_.front();
        double dx = front.x - current_x;
        double dy = front.y - current_y;
        if (std::sqrt(dx*dx + dy*dy) < dist_thresh_) {
            goal_queue_.erase(goal_queue_.begin());
        } else {
            break;
        }
    }

    if (!goal_queue_.empty()) {
        goal_x_       = goal_queue_.front().x;
        goal_y_       = goal_queue_.front().y;
        goal_theta_   = goal_queue_.front().theta;
        goal_queue_.erase(goal_queue_.begin());
        goal_received_ = true;
    } else {
        goal_received_ = false;
    }
}

geometry_msgs::msg::Twist RTRController::computeVelocityCommands(double x, double y, double theta)
{
    geometry_msgs::msg::Twist cmd;
    if (!goal_received_) return cmd;

    double dx           = goal_x_ - x;
    double dy           = goal_y_ - y;
    double target_angle = std::atan2(dy, dx);
    double dist_error     = std::sqrt(dx*dx + dy*dy);
    double angle_error  = wrapToPi(target_angle - theta);

       // PID on the heading error. Returns an angular velocity (rad/s).
    auto angular_pid = [&](double e) {
        ang_error_sum_ = std::clamp(ang_error_sum_ + e * dt_, -integral_limit_, integral_limit_);
        double d = (e - ang_error_last_) / dt_;
        ang_error_last_ = e;
        return Kp_ang * e + Ki_ang * ang_error_sum_ + Kd_ang * d;
    };

    // PID on the distance error. Returns a linear velocity (m/s).
    auto linear_pid = [&](double e) {
        lin_error_sum_ = std::clamp(lin_error_sum_ + e * dt_, -integral_limit_, integral_limit_);
        double d = (e - lin_error_last_) / dt_;
        lin_error_last_ = e;
        return Kp_lin * e + Ki_lin * lin_error_sum_ + Kd_lin * d;
    };

    if (dist_error > dist_thresh_ && std::fabs(angle_error) > angle_thresh_) {
        // STATE 1: rotate toward the target, do not drive forward
        cmd.linear.x  = 0.0;
        cmd.angular.z = angular_pid(angle_error);
    }
    else if (dist_error > dist_thresh_) {
        // STATE 2: drive forward and keep correcting the heading
        cmd.linear.x  = linear_pid(dist_error);
        cmd.angular.z = angular_pid(angle_error);
    }
    else {
        // STATE 3: at the goal position, rotate to the final heading
        double final_error = wrapToPi(goal_theta_ - theta);
        if (std::fabs(final_error) > angle_thresh_) {
            cmd.linear.x  = 0.0;
            cmd.angular.z = angular_pid(final_error);
        } else {
            // Waypoint done. Clear the PID memory and go to the next waypoint.
            resetPID();
            loadNextGoal();
        }
    }

    // Safety limits
    cmd.linear.x  = std::clamp(cmd.linear.x,  -0.3, 0.3);
    cmd.angular.z = std::clamp(cmd.angular.z, -1.0, 1.0);
    return cmd;
}

void RTRController::resetPID()
{
    lin_error_sum_ = lin_error_last_ = 0.0;
    ang_error_sum_ = ang_error_last_ = 0.0;
}

void RTRController::loadNextGoal()
{
    if (!goal_queue_.empty()) {
        goal_x_     = goal_queue_.front().x;
        goal_y_     = goal_queue_.front().y;
        goal_theta_ = goal_queue_.front().theta;
        goal_queue_.erase(goal_queue_.begin());
        RCLCPP_INFO(rclcpp::get_logger("rtr_controller"), "Moving to next goal at %.2f %.2f", goal_x_, goal_y_);
    } else {
        goal_received_ = false;
    }
}
