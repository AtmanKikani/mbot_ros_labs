#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <mbot_interfaces/msg/pose2_d_array.hpp>
#include <mbot_interfaces/msg/battery_adc.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <algorithm>
#include <chrono>
#include <stdexcept>
#include <string>

// Both controllers are built in; pick one at runtime with -p controller:=rtr|pure_pursuit (default rtr).
#include "controllers/rtr_controller.hpp"
#include "controllers/pure_pursuit_controller.hpp"
#include "controllers/raceline_controller.hpp"

class ControllerNode : public rclcpp::Node
{
public:
    ControllerNode() : Node("controller_node")
    {
        this->declare_parameter<bool>("use_localization", false);
        use_localization_ = this->get_parameter("use_localization").as_bool();

        controller_type_ = this->declare_parameter<std::string>("controller", "rtr");
        if (controller_type_ != "rtr" && controller_type_ != "pure_pursuit" && controller_type_ != "raceline") {
            RCLCPP_FATAL(get_logger(), "controller must be 'rtr', 'pure_pursuit' or 'raceline' (got '%s')", controller_type_.c_str());
            throw std::invalid_argument("controller");
        }

        // Pure pursuit mode sets the pure pursuit defaults (precise | race); any parameter below overrides it.
        const std::string mode = this->declare_parameter<std::string>("mode", "precise");
        if (!pp_.applyMode(mode)) {
            RCLCPP_FATAL(get_logger(), "mode must be 'precise' or 'race' (got '%s')", mode.c_str());
            throw std::invalid_argument("mode");
        }
        const bool pp = (controller_type_ == "pure_pursuit");

        // Shared limits (both controllers). Defaults: RTR's, or the pure pursuit mode's.
        double max_lin = this->declare_parameter<double>("max_linear_vel", pp ? pp_.linear_speed : 0.3);
        double max_ang = this->declare_parameter<double>("max_angular_vel", pp ? pp_.angular_speed_limit : 1.0);
        double kp_lin  = this->declare_parameter<double>("kp_linear", 1.0);   // RTR only
        double kp_ang  = this->declare_parameter<double>("kp_angular", pp ? pp_.angular_gain : 2.0);
        double acc_lin = this->declare_parameter<double>("max_linear_accel", pp ? pp_.max_lin_accel : 0.6);
        double acc_ang = this->declare_parameter<double>("max_angular_accel", pp ? pp_.max_ang_accel : 3.0);
        double dec_lin = this->declare_parameter<double>("max_linear_decel", pp ? pp_.max_lin_decel : acc_lin);
        double dec_ang = this->declare_parameter<double>("max_angular_decel", pp ? pp_.max_ang_decel : acc_ang);

        rtr_.setDecel(dec_lin, dec_ang);
        rtr_.setLimits(max_lin, max_ang);
        rtr_.setGains(kp_lin, kp_ang);
        rtr_.setAccel(acc_lin, acc_ang);

        // Regulated pure pursuit
        pp_.linear_speed        = max_lin;
        pp_.angular_speed_limit = max_ang;
        pp_.angular_gain        = kp_ang;
        pp_.max_lin_accel = acc_lin;  pp_.max_lin_decel = dec_lin;
        pp_.max_ang_accel = acc_ang;  pp_.max_ang_decel = dec_ang;
        auto pd = [this](const char* name, double& field) { field = this->declare_parameter<double>(name, field); };
        pd("lookahead", pp_.lookahead_distance);
        pd("lookahead_time", pp_.lookahead_time);
        pd("lookahead_min", pp_.lookahead_min);
        pd("lookahead_max", pp_.lookahead_max);
        pd("base_radius", pp_.base_radius);
        pd("wheel_speed_max_left", pp_.wheel_speed_max_left);
        pd("wheel_speed_max_right", pp_.wheel_speed_max_right);
        pd("max_lateral_accel", pp_.max_lateral_accel);
        pd("latency", pp_.latency);
        pd("stop_turn_angle", pp_.stop_turn_angle);
        pd("goal_threshold", pp_.goal_threshold);
        pd("heading_threshold", pp_.heading_threshold);
        pd("battery_v_ref", pp_.battery_v_ref);
        pd("battery_v_stall", pp_.battery_v_stall);
        pp_.corner_preview = this->declare_parameter<bool>("corner_preview", pp_.corner_preview);

        // Raceline tracker (planned line from scripts/event1_raceline.py via raceline_publisher)
        pd("race_speed_scale", rl_.speed_scale);
        pd("race_margin", rl_.margin);
        pd("race_accel", rl_.max_accel);
        pd("race_decel", rl_.max_decel);
        pd("race_lateral_accel", rl_.max_lateral_accel);
        pd("race_yaw_accel", rl_.max_yaw_accel);
        pd("race_tracking_length", rl_.tracking_length);
        pd("race_pose_latency", rl_.pose_latency);
        pd("race_wheel_lag", rl_.wheel_lag);
        pd("race_abort_error", rl_.abort_error);
        pd("race_end_heading_tolerance", rl_.end_heading_tolerance);
        pd("race_wheel_top_left", rl_.wheel_top_left);
        pd("race_wheel_top_right", rl_.wheel_top_right);

        // Battery voltage -> wheel speed limits (low-passed, tau 0.5 s, like the firmware's desaturation)
        battery_sub_ = create_subscription<mbot_interfaces::msg::BatteryADC>(
            "/battery_adc", rclcpp::SensorDataQoS(),
            [this](const mbot_interfaces::msg::BatteryADC::SharedPtr msg) {
                const double v = msg->volts[3];
                if (v < 6.0) return;
                const double t = this->now().seconds();
                if (vbatt_ <= 0.0) vbatt_ = v;
                else vbatt_ += (v - vbatt_) * std::min(1.0, (t - vbatt_t_) / 0.5);
                vbatt_t_ = t;
                pp_.setBatteryVoltage(vbatt_);
                rl_.setBatteryVoltage(vbatt_);
            });

        if (controller_type_ == "raceline")
            RCLCPP_INFO(get_logger(), "Controller: raceline | speed scale %.2f, margin %.2f | accel %.1f, decel %.1f m/s^2 | tracking length %.2f m | aborts beyond %.0f cm",
                        rl_.speed_scale, rl_.margin, rl_.max_accel, rl_.max_decel, rl_.tracking_length, 100 * rl_.abort_error);
        else RCLCPP_INFO(get_logger(), "Controller: %s | Limits: %.2f m/s, %.2f rad/s | Kp lin %.2f ang %.2f | accel %.2f m/s^2, %.2f rad/s^2 | decel %.2f m/s^2, %.2f rad/s^2",
                    controller_type_.c_str(), max_lin, max_ang, kp_lin, kp_ang, acc_lin, acc_ang, dec_lin, dec_ang);
        if (pp)
            RCLCPP_INFO(get_logger(), "Pure pursuit mode %s | lookahead %.2f m (time %.2f s, %.2f-%.2f m) | wheels L %.2f R %.2f m/s | lateral %.2f m/s^2 | latency %.2f s | stop turns > %.0f deg | corner preview %s",
                        mode.c_str(), pp_.lookahead_distance, pp_.lookahead_time, pp_.lookahead_min, pp_.lookahead_max,
                        pp_.wheel_speed_max_left, pp_.wheel_speed_max_right, pp_.max_lateral_accel, pp_.latency,
                        pp_.stop_turn_angle * 180.0 / M_PI, pp_.corner_preview ? "on" : "off");

        if (use_localization_) {
            RCLCPP_INFO(get_logger(), "Using LOCALIZATION mode (TF map->base_footprint)");
            tf_buffer_   = std::make_shared<tf2_ros::Buffer>(this->get_clock());
            tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);
        } else {
            RCLCPP_INFO(get_logger(), "Using ODOMETRY mode (/odom topic)");
            odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
                "/odom", rclcpp::SensorDataQoS(),
                [this](const nav_msgs::msg::Odometry::SharedPtr msg) {
                    current_x_     = msg->pose.pose.position.x;
                    current_y_     = msg->pose.pose.position.y;
                    current_theta_ = yawFromQuaternion(msg->pose.pose.orientation);
                    current_v_     = msg->twist.twist.linear.x;
                    current_w_     = msg->twist.twist.angular.z;
                    pose_time_     = std::chrono::steady_clock::now();
                    have_pose_     = true;
                });
        }

        waypoints_sub_ = create_subscription<mbot_interfaces::msg::Pose2DArray>(
            "/waypoints", rclcpp::QoS(1).transient_local(),
            [this](const mbot_interfaces::msg::Pose2DArray::SharedPtr msg) {
                if (controller_type_ == "raceline") { startRaceline(*msg); return; }
                if (controller_type_ == "rtr") rtr_.setPlan(msg->poses, current_x_, current_y_);
                else                           pp_.setPlan(msg->poses, current_x_, current_y_);
                RCLCPP_INFO(get_logger(), "Received %zu waypoints", msg->poses.size());
            });

        cmd_vel_pub_ = create_publisher<geometry_msgs::msg::Twist>("/cmd_vel", 10);

        timer_ = create_wall_timer(std::chrono::milliseconds(50), [this]() { timerCallback(); });

        RCLCPP_INFO(get_logger(), "ControllerNode initialized");
    }

private:
    bool   use_localization_{false};
    double current_x_{0}, current_y_{0}, current_theta_{0};

    std::string          controller_type_;
    RTRController        rtr_;
    PurePursuitController pp_;
    RacelineController    rl_;
    double current_v_{0}, current_w_{0};
    std::chrono::steady_clock::time_point pose_time_{};
    bool   have_pose_{false};
    int    race_end_tick_{0};
    rclcpp::Time race_start_;

    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr            odom_sub_;
    rclcpp::Subscription<mbot_interfaces::msg::Pose2DArray>::SharedPtr  waypoints_sub_;
    rclcpp::Subscription<mbot_interfaces::msg::BatteryADC>::SharedPtr   battery_sub_;
    double vbatt_{0.0}, vbatt_t_{0.0};
    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr             cmd_vel_pub_;
    rclcpp::TimerBase::SharedPtr                                        timer_;

    std::shared_ptr<tf2_ros::Buffer>            tf_buffer_;
    std::shared_ptr<tf2_ros::TransformListener> tf_listener_;

    void startRaceline(const mbot_interfaces::msg::Pose2DArray& msg)
    {
        if (use_localization_ || !have_pose_ || vbatt_ <= 0.0) {
            RCLCPP_ERROR(get_logger(), "Raceline refused: %s", use_localization_ ? "odometry mode only"
                         : "no /odom or /battery_adc from the firmware");
            return;
        }
        if (!rl_.setPlan(msg.poses, current_x_, current_y_, current_theta_)) {
            RCLCPP_ERROR(get_logger(), "Raceline refused: %s", rl_.error().c_str());
            return;
        }
        race_start_ = now();
        RCLCPP_INFO(get_logger(), "Raceline GO: %.2f m, planned %.2f s at %.2f V", rl_.length(), rl_.plannedTime(), vbatt_);
    }

    void racelineTick()
    {
        const bool was_active = !rl_.done();
        const double age = std::chrono::duration<double>(std::chrono::steady_clock::now() - pose_time_).count();
        const auto cmd = rl_.computeVelocityCommands(current_x_, current_y_, current_theta_, current_v_, current_w_, age);
        cmd_vel_pub_->publish(cmd);
        if (was_active && rl_.done()) race_end_tick_ = 10;                 // report the pose once it has settled
        else if (race_end_tick_ > 0 && --race_end_tick_ == 0)
            RCLCPP_INFO(get_logger(), "End pose by odometry: x %+.1f cm, y %+.1f cm, heading %+.1f deg from the start pose",
                        100 * current_x_, 100 * current_y_, current_theta_ * 180.0 / M_PI);
        if (!rl_.done())
            RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 1000, "%.2f/%.2f m  v %.2f (measured %.2f) m/s  off line %+.1f cm  battery %.2f V",
                                 rl_.progress(), rl_.length(), cmd.linear.x, current_v_, 100 * rl_.crossTrackError(), vbatt_);
        else if (was_active && rl_.aborted())
            RCLCPP_ERROR(get_logger(), "Raceline ABORTED at %.2f m: %s", rl_.progress(), rl_.error().c_str());
        else if (was_active)
            RCLCPP_INFO(get_logger(), "Raceline done: %.2f s (planned %.2f), worst line error %.1f cm by odometry",
                        (now() - race_start_).seconds(), rl_.plannedTime(), 100 * rl_.maxCrossTrackError());
    }

    void timerCallback()
    {
        if (use_localization_) {
            try {
                auto tf = tf_buffer_->lookupTransform("map", "base_footprint", rclcpp::Time(0));
                current_x_     = tf.transform.translation.x;
                current_y_     = tf.transform.translation.y;
                current_theta_ = yawFromQuaternion(tf.transform.rotation);
            } catch (tf2::TransformException& ex) {
                RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 1000,
                    "Cannot get map->base_footprint: %s", ex.what());
                return;
            }
        }

        if (controller_type_ == "raceline") { racelineTick(); return; }

        auto cmd = (controller_type_ == "rtr")
            ? rtr_.computeVelocityCommands(current_x_, current_y_, current_theta_)
            : pp_.computeVelocityCommands(current_x_, current_y_, current_theta_);
        cmd_vel_pub_->publish(cmd);
        if (controller_type_ == "pure_pursuit" && !pp_.done())
            RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 1000, "v %.2f m/s  w %.2f rad/s  limit: %s  lookahead %.2f m  battery %.2f V (wheel limits x%.2f)",
                                 cmd.linear.x, cmd.angular.z, pp_.limitReason(), pp_.lookahead(), vbatt_, pp_.wheelLimitScale());
    }

};

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<ControllerNode>());
    rclcpp::shutdown();
    return 0;
}
