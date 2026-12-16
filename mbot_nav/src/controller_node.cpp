#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <mbot_interfaces/msg/pose2_d_array.hpp>
#include <mbot_interfaces/msg/battery_adc.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <std_msgs/msg/float64.hpp>
#include <std_msgs/msg/string.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <stdexcept>
#include <string>

// Both controllers are built in; pick one at runtime with -p controller:=rtr|pure_pursuit (default rtr).
#include "controllers/rtr_controller.hpp"
#include "controllers/pure_pursuit_controller.hpp"
#include "controllers/raceline_controller.hpp"
#include "safety_layer.hpp"

// Event 2 additions (EVENT2_INTERFACES.md), all active only in localization mode unless a parameter says otherwise:
// stale-pose stop, safety layer on the raw scans, small corrections in reverse, /spin_request, /controller_status.
// Odometry mode (Event 1) drives exactly as before.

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
        if (use_localization_) {
            // The pose has no drift here, so finish tighter: 1 cm and 1.5 deg. Slower turns keep the scans sharp.
            pp_.goal_threshold = 0.008;  pp_.heading_threshold = 0.02;
            pp_.angular_speed_limit = std::min(pp_.angular_speed_limit, 1.2);
            pp_.fine_approach = true;
            pp_.latency = 0.08;   // pose age plus wheel lag (nav_check: best of 0, 0.06, 0.1, 0.15)
        }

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
        pp_.fine_approach = this->declare_parameter<bool>("fine_approach", pp_.fine_approach);
        pd("fine_distance", pp_.fine_distance);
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

        // Safety layer and the other Event 2 behaviour
        safety_on_        = this->declare_parameter<bool>("safety", use_localization_);
        ignore_old_plans_ = this->declare_parameter<bool>("ignore_old_plans", use_localization_);
        pd("pose_timeout", pose_timeout_);            // s: stop when map->base_footprint is older
        pd("scan_timeout", scan_timeout_);            // s: stop when no scan arrived for this long (safety on)
        pd("scan_publish_delay", scan_publish_delay_);
        pd("spin_speed", spin_speed_);                // rad/s for /spin_request
        pd("look_speed", look_speed_);                // rad/s for /look_request
        pd("spin_accel", spin_accel_);                // rad/s^2
        pd("safety_front", safety_.front);
        pd("safety_rear", safety_.rear);
        pd("safety_half_width", safety_.half_width);
        pd("safety_turn_radius", safety_.turn_radius);
        pd("safety_margin", safety_.margin);
        pd("safety_reaction", safety_.reaction);
        pd("safety_decel", safety_.decel);
        pd("safety_near_distance", safety_.near_distance);
        pd("safety_near_speed", safety_.near_speed);
        pd("safety_memory", safety_.memory);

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

        if (use_localization_ || safety_on_) {
            tf_buffer_   = std::make_shared<tf2_ros::Buffer>(this->get_clock());
            tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);
        }
        if (safety_on_) {
            RCLCPP_INFO(get_logger(), "Safety layer ON: outline %.0f mm front, %.0f rear, %.0f half width, %.0f margin",
                        1e3 * safety_.front, 1e3 * safety_.rear, 1e3 * safety_.half_width, 1e3 * safety_.margin);
            scan_sub_ = create_subscription<sensor_msgs::msg::LaserScan>(
                "/scan", rclcpp::SensorDataQoS(),
                [this](const sensor_msgs::msg::LaserScan::SharedPtr msg) { scanCallback(*msg); });
        } else {
            RCLCPP_INFO(get_logger(), "Safety layer off");
        }

        if (use_localization_) {
            RCLCPP_INFO(get_logger(), "Using LOCALIZATION mode (TF map->base_footprint)");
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

        start_ns_ = std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::system_clock::now().time_since_epoch()).count();
        waypoints_sub_ = create_subscription<mbot_interfaces::msg::Pose2DArray>(
            "/waypoints", rclcpp::QoS(1).transient_local(),
            [this](const mbot_interfaces::msg::Pose2DArray::SharedPtr msg, const rclcpp::MessageInfo& info) {
                // The topic is latched: after a restart the middleware hands us the plan from before. Don't drive it.
                const int64_t sent = info.get_rmw_message_info().source_timestamp;
                if (ignore_old_plans_ && sent > 0 && sent < start_ns_) {
                    RCLCPP_WARN(get_logger(), "Ignored a plan sent %.1f s before this node started", 1e-9 * (start_ns_ - sent));
                    return;
                }
                if (msg->poses.empty()) {
                    pp_.stop(); rl_.stop(); rtr_stopped_ = true; spinning_ = false;
                    RCLCPP_INFO(get_logger(), "Empty plan: stopping");
                    return;
                }
                spinning_ = false;
                if (controller_type_ == "raceline") { startRaceline(*msg); return; }
                rtr_stopped_ = false;
                if (controller_type_ == "rtr") rtr_.setPlan(msg->poses, current_x_, current_y_);
                else {
                    if (use_localization_ && !updatePose()) RCLCPP_WARN(get_logger(), "Plan received without a fresh pose");
                    pp_.setPlan(msg->poses, current_x_, current_y_, current_theta_);
                }
                RCLCPP_INFO(get_logger(), "Received %zu waypoints", msg->poses.size());
            });

        // Same turn, but slow enough for the camera to read tags on the way
        look_sub_ = create_subscription<std_msgs::msg::Float64>(
            "/look_request", 10, [this](const std_msgs::msg::Float64::SharedPtr msg) { startSpin(msg->data, look_speed_); });
        spin_sub_ = create_subscription<std_msgs::msg::Float64>(
            "/spin_request", 10, [this](const std_msgs::msg::Float64::SharedPtr msg) { startSpin(msg->data, spin_speed_); });
        status_pub_ = create_publisher<std_msgs::msg::String>("/controller_status", rclcpp::QoS(1).transient_local());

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

    // ---- Event 2 ----
    bool   safety_on_{false}, ignore_old_plans_{false}, rtr_stopped_{false};
    double pose_timeout_{0.5}, scan_timeout_{0.5}, scan_publish_delay_{0.043};
    int64_t start_ns_{0};
    SafetyLayer safety_;
    std::chrono::steady_clock::time_point scan_time_{};
    bool   have_scan_{false};
    int    blocked_ticks_{0}, status_ticks_{0};
    std::string status_;
    bool   spinning_{false}, spin_have_last_{false};
    double spin_left_{0.0}, spin_last_th_{0.0}, spin_w_{0.0}, spin_speed_{0.8}, look_speed_{0.5}, spin_rate_{0.8}, spin_accel_{2.0};
    rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
    rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr      spin_sub_, look_sub_;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr          status_pub_;

    static SafetyLayer::Pose toPose(const geometry_msgs::msg::TransformStamped& t)
    {
        return {t.transform.translation.x, t.transform.translation.y, yawFromQuaternion(t.transform.rotation)};
    }

    // Newest map->base_footprint into current_*. False if it's missing or older than pose_timeout.
    bool updatePose()
    {
        try {
            const auto tf = tf_buffer_->lookupTransform("map", "base_footprint", tf2::TimePointZero);
            const double age = (now() - rclcpp::Time(tf.header.stamp)).seconds();
            if (age > pose_timeout_) {
                RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000, "Pose is %.2f s old: stopped", age);
                return false;
            }
            const auto p = toPose(tf);
            current_x_ = p.x; current_y_ = p.y; current_theta_ = p.th;
            return true;
        } catch (tf2::TransformException& ex) {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "Cannot get map->base_footprint: %s", ex.what());
            return false;
        }
    }

    // Newest odom->base_footprint. False if missing or old.
    bool odomPose(SafetyLayer::Pose& p)
    {
        try {
            const auto tf = tf_buffer_->lookupTransform("odom", "base_footprint", tf2::TimePointZero);
            p = toPose(tf);
            return (now() - rclcpp::Time(tf.header.stamp)).seconds() < pose_timeout_;
        } catch (tf2::TransformException&) { return false; }
    }

    // Scan -> points in the odometry frame, each ray from where the robot was when it was measured. The rays are stored
    // newest first and the lidar is mounted turned by pi (see mbot_slam). The scan ends scan_publish_delay before its
    // message goes out, one period after the stamp.
    void scanCallback(const sensor_msgs::msg::LaserScan& scan)
    {
        const double T = scan.scan_time > 0.01 && scan.scan_time < 0.5 ? scan.scan_time : 0.13;
        const rclcpp::Time t1 = rclcpp::Time(scan.header.stamp) + rclcpp::Duration::from_seconds(T - scan_publish_delay_);
        SafetyLayer::Pose a, b;
        auto at = [&](const rclcpp::Time& t) {
            try { return toPose(tf_buffer_->lookupTransform("odom", "base_footprint", t)); }
            catch (tf2::ExtrapolationException&) { return toPose(tf_buffer_->lookupTransform("odom", "base_footprint", tf2::TimePointZero)); }
        };
        try { a = at(t1 - rclcpp::Duration::from_seconds(T)); b = at(t1); }
        catch (tf2::TransformException& ex) {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "Safety layer has no odometry: %s", ex.what());
            return;                                        // scan_time_ isn't updated, so the robot stops
        }
        const size_t n = scan.ranges.size();
        const double dth = wrapToPi(b.th - a.th);
        std::vector<std::pair<double, double>> pts;
        for (size_t i = 0; i < n; ++i) {
            const double r = scan.ranges[i];
            if (!std::isfinite(r) || r < 0.10 || r > safety_.range + 0.1) continue;
            const double f = n > 1 ? static_cast<double>(n - 1 - i) / (n - 1) : 1.0;
            const double th = a.th + f * dth + scan.angle_min + i * scan.angle_increment + M_PI;
            pts.emplace_back(a.x + f * (b.x - a.x) + r * std::cos(th), a.y + f * (b.y - a.y) + r * std::sin(th));
        }
        safety_.addPoints(pts, b, now().seconds());
        scan_time_ = std::chrono::steady_clock::now();
        have_scan_ = true;
    }

    void setStatus(const std::string& st)
    {
        if (st != status_ || ++status_ticks_ >= 10) {      // on change and at 2 Hz
            status_ = st; status_ticks_ = 0;
            std_msgs::msg::String m; m.data = st; status_pub_->publish(m);
        }
    }

    void startSpin(double angle, double speed)
    {
        if (controller_type_ == "raceline" || !std::isfinite(angle)) return;
        pp_.stop(); rtr_stopped_ = true;
        spinning_ = true; spin_left_ = angle; spin_rate_ = speed; spin_w_ = 0.0; spin_have_last_ = false;
        RCLCPP_INFO(get_logger(), "Spin by %.0f deg at %.1f rad/s", angle * 180.0 / M_PI, speed);
    }

    // /spin_request, /look_request: turn on the spot by an angle measured with odometry, so it also works before localisation.
    geometry_msgs::msg::Twist spinCommand(double th)
    {
        geometry_msgs::msg::Twist cmd;
        if (spin_have_last_) spin_left_ -= wrapToPi(th - spin_last_th_);
        spin_last_th_ = th; spin_have_last_ = true;
        if (std::fabs(spin_left_) < 0.02) { spinning_ = false; return cmd; }
        // Brake so that it ends on the angle; 0.15 s covers the wheel lag and the age of the heading
        const double left = std::fabs(spin_left_);
        double w = std::min(spin_rate_, spin_accel_ * (-0.15 + std::sqrt(0.0225 + 2.0 * left / spin_accel_)));
        w = std::copysign(std::max(w, 0.15), spin_left_);
        spin_w_ = std::clamp(w, spin_w_ - spin_accel_ * 0.05, spin_w_ + spin_accel_ * 0.05);
        cmd.angular.z = spin_w_;
        return cmd;
    }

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
        if (controller_type_ == "raceline") { racelineTick(); return; }

        // 1. Pose. A spin only needs odometry, so it works before the robot is localised.
        SafetyLayer::Pose odom;
        bool odom_ok = true;
        if (tf_buffer_) odom_ok = odomPose(odom);
        else            odom.th = current_theta_;
        const bool pose_ok = use_localization_ ? updatePose() : true;
        const bool scan_ok = !safety_on_ || (have_scan_ && std::chrono::duration<double>(std::chrono::steady_clock::now() - scan_time_).count() < scan_timeout_);

        if (!(spinning_ ? odom_ok : pose_ok) || !scan_ok || (safety_on_ && !odom_ok)) {
            // Keep the plan: driving goes on when pose and scans come back
            if (!scan_ok) RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000, "No recent /scan: stopped");
            cmd_vel_pub_->publish(geometry_msgs::msg::Twist());
            pp_.setLastCommand(0.0, 0.0); spin_w_ = 0.0; spin_have_last_ = false; blocked_ticks_ = 0;
            setStatus("stale_pose");
            return;
        }

        // 2. Command
        geometry_msgs::msg::Twist cmd;
        const bool rtr = controller_type_ == "rtr", was_spinning = spinning_;
        if (spinning_ && pp_.done())      cmd = spinCommand(odom.th);
        else if (rtr && !rtr_stopped_)    cmd = rtr_.computeVelocityCommands(current_x_, current_y_, current_theta_);
        else if (!rtr)                    cmd = pp_.computeVelocityCommands(current_x_, current_y_, current_theta_);   // also brakes before a spin

        // 3. Safety
        if (safety_on_) {
            const auto lim = safety_.limit(odom, cmd.linear.x, cmd.angular.z, now().seconds());
            if (lim.scale < 1.0) {
                cmd.linear.x = lim.v; cmd.angular.z = lim.w;
                if (was_spinning) spin_w_ = lim.w;
                else              pp_.setLastCommand(lim.v, lim.w);
                RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 1000, "%s: nearest %.0f mm from the outline",
                                     lim.blocked ? "EMERGENCY STOP" : "Slowed near a wall", 1e3 * lim.nearest);
            }
            blocked_ticks_ = lim.blocked ? blocked_ticks_ + 1 : 0;
            if (spinning_ && blocked_ticks_ > 100) {
                RCLCPP_WARN(get_logger(), "Spin given up: blocked for 5 s, %.0f deg left", spin_left_ * 180.0 / M_PI);
                spinning_ = false;
            }
        }
        cmd_vel_pub_->publish(cmd);

        const bool active = spinning_ || (rtr ? (cmd.linear.x != 0.0 || cmd.angular.z != 0.0) : !pp_.done());
        if (active && blocked_ticks_ >= 4) setStatus("blocked");
        else if (spinning_)                setStatus("spinning");
        else                               setStatus(active ? "driving" : "idle");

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
