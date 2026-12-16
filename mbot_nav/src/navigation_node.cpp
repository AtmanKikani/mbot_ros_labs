#include "rclcpp/rclcpp.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "nav_msgs/msg/path.hpp"
#include "geometry_msgs/msg/pose2_d.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/pose_array.hpp"
#include "geometry_msgs/msg/pose_with_covariance_stamped.hpp"
#include "std_msgs/msg/empty.hpp"
#include "std_msgs/msg/string.hpp"
#include "mbot_interfaces/msg/pose2_d_array.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"
#include "tf2/exceptions.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include <algorithm>
#include <memory>
#include <optional>
#include <cmath>
#include <string>
#include <vector>
#include "obstacle_distance_grid.hpp"
#include "utils.hpp"

#include "planners/astar_planner.hpp"

// Turns goals into waypoints for controller_node and follows up until the robot is there (EVENT2_INTERFACES.md).
//
//   /goal_pose   exact pose. After the controller finishes, the pose is checked while standing still and corrected.
//   /goal_point  near a point: reached within 10 cm, or at the closest place the robot can get to (within goal_snap).
//
// It replans only when there is a reason: the latest map blocks the path, the robot left the path, or the controller
// stopped before the goal. With pose_source "manual" (RViz) it only plans and shows a path, as in Checkpoint 3.

class NavigationNode : public rclcpp::Node
{
public:
    NavigationNode()
        : Node("navigation_node")
    {
        pose_source_ = this->declare_parameter<std::string>("pose_source", "manual");
        RCLCPP_INFO(this->get_logger(), "Pose source: %s", pose_source_.c_str());

        auto pd = [this](const char* name, double& field) { field = this->declare_parameter<double>(name, field); };
        pd("clearance", planner_.clearance);
        pd("clearance_soft", planner_.clearance_soft);
        pd("clearance_weight", planner_.clearance_weight);
        pd("escape_radius", planner_.escape_radius);
        pd("goal_snap", planner_.goal_snap);
        pd("blocked_clearance", blocked_clearance_);
        pd("off_path_distance", off_path_distance_);
        pd("point_tolerance", point_tolerance_);
        pd("pose_tolerance", pose_tolerance_);
        pd("heading_tolerance", heading_tolerance_);
        pd("settle_time", settle_time_);
        pd("plan_timeout", plan_timeout_);
        pd("tag_obstacle_radius", tag_radius_);

        // Publishers
        waypoints_pub_ = this->create_publisher<mbot_interfaces::msg::Pose2DArray>(
            "/waypoints", rclcpp::QoS(1).transient_local());
        path_pub_ = this->create_publisher<nav_msgs::msg::Path>("/planned_path", 10);
        status_pub_ = this->create_publisher<std_msgs::msg::String>("/nav_status", rclcpp::QoS(1).transient_local());

        if (pose_source_ == "tf") {
            tf_buffer_ = std::make_shared<tf2_ros::Buffer>(this->get_clock());
            tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);
            timer_ = this->create_wall_timer(std::chrono::milliseconds(100), std::bind(&NavigationNode::tick, this));
            controller_sub_ = this->create_subscription<std_msgs::msg::String>(
                "/controller_status", rclcpp::QoS(1).transient_local(),
                [this](const std_msgs::msg::String::SharedPtr msg) { controllerCallback(msg->data); });
        } else {
            initial_pose_sub_ = this->create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
                "/initialpose",
                rclcpp::QoS(10),
                std::bind(&NavigationNode::initialPoseCallback, this, std::placeholders::_1));
        }

        map_sub_ = this->create_subscription<nav_msgs::msg::OccupancyGrid>(
            "/map",
            rclcpp::QoS(rclcpp::KeepLast(1)).transient_local().reliable(),
            std::bind(&NavigationNode::mapCallback, this, std::placeholders::_1));

        goal_pose_sub_ = this->create_subscription<geometry_msgs::msg::PoseStamped>(
            "/goal_pose", rclcpp::QoS(10),
            [this](const geometry_msgs::msg::PoseStamped::SharedPtr msg) { goalCallback(*msg, true); });
        goal_point_sub_ = this->create_subscription<geometry_msgs::msg::PoseStamped>(
            "/goal_point", rclcpp::QoS(10),
            [this](const geometry_msgs::msg::PoseStamped::SharedPtr msg) { goalCallback(*msg, false); });
        cancel_sub_ = this->create_subscription<std_msgs::msg::Empty>(
            "/goal_cancel", rclcpp::QoS(10), [this](const std_msgs::msg::Empty::SharedPtr) {
                RCLCPP_INFO(get_logger(), "Goal cancelled");
                stopRobot(); goal_pose_.reset(); setState("idle");
            });
        tags_sub_ = this->create_subscription<geometry_msgs::msg::PoseArray>(
            "/tag_obstacles", rclcpp::QoS(1).transient_local(),
            [this](const geometry_msgs::msg::PoseArray::SharedPtr msg) {
                std::vector<ObstacleDistanceGrid::Disc> discs;
                for (const auto& p : msg->poses) discs.push_back({p.position.x, p.position.y, tag_radius_});
                dist_grid_.setDiscs(discs);
                map_changed_ = true;
            });
        setState("idle");
    }

private:
    // Subscriptions
    rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr map_sub_;
    rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr initial_pose_sub_;
    rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr goal_pose_sub_, goal_point_sub_;
    rclcpp::Subscription<std_msgs::msg::Empty>::SharedPtr cancel_sub_;
    rclcpp::Subscription<geometry_msgs::msg::PoseArray>::SharedPtr tags_sub_;
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr controller_sub_;

    // Publishers
    rclcpp::Publisher<mbot_interfaces::msg::Pose2DArray>::SharedPtr waypoints_pub_;
    rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_pub_;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_;

    // Data
    bool have_map_{false}, map_changed_{false};
    std::optional<geometry_msgs::msg::Pose2D> robot_pose_;
    std::optional<geometry_msgs::msg::Pose2D> goal_pose_;
    bool exact_{true};                          // /goal_pose or /goal_point
    int64_t goal_stamp_{0};
    std::string state_{"idle"};
    int status_ticks_{0};
    mbot_interfaces::msg::Pose2DArray plan_;    // what the controller is driving now
    geometry_msgs::msg::Pose2D plan_from_;      // robot pose when it was made

    AStarPlanner planner_;
    ObstacleDistanceGrid dist_grid_;

    // TF support
    std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
    std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
    std::string pose_source_;  // "manual" or "tf"
    rclcpp::TimerBase::SharedPtr timer_;

    // Tunables
    double blocked_clearance_{0.135};  // m: replan when the path gets closer to a wall than this. Below the planning
                                       //    clearance, so a wall that flickers by one cell doesn't cause replans
    double off_path_distance_{0.12};   // m
    double point_tolerance_{0.10};     // m
    double pose_tolerance_{0.012};     // m: /goal_pose, checked at rest. The controller aims for 0.8 cm
    double heading_tolerance_{0.03};   // rad
    double settle_time_{0.5};          // s to stand still before judging the pose
    double plan_timeout_{6.0};         // s without any path before a goal has failed
    double tag_radius_{0.06};          // m

    // Follow-up
    std::string controller_{""};
    bool saw_driving_{false}, backing_off_{false};
    rclcpp::Time sent_{0, 0, RCL_ROS_TIME}, idle_since_{0, 0, RCL_ROS_TIME}, blocked_since_{0, 0, RCL_ROS_TIME},
                 no_path_since_{0, 0, RCL_ROS_TIME}, last_try_{0, 0, RCL_ROS_TIME};
    int corrections_{0}, recoveries_{0}, restarts_{0};

    static bool isSet(const rclcpp::Time& t) { return t.nanoseconds() != 0; }
    static rclcpp::Time never() { return rclcpp::Time(0, 0, RCL_ROS_TIME); }
    double since(const rclcpp::Time& t) { return (this->now() - t).seconds(); }

    void setState(const std::string& st)
    {
        state_ = st; status_ticks_ = 0;
        std_msgs::msg::String m;
        m.data = st + " " + std::to_string(goal_stamp_);
        status_pub_->publish(m);
    }

    void mapCallback(const nav_msgs::msg::OccupancyGrid::SharedPtr msg)
    {
        dist_grid_.computeDistFromMap(*msg);
        have_map_ = map_changed_ = true;
    }

    void controllerCallback(const std::string& st)
    {
        if (st != controller_) {
            if (st == "idle") idle_since_ = this->now();
            if (st == "blocked") blocked_since_ = this->now();
            controller_ = st;
        }
        if (st == "driving" || st == "blocked") saw_driving_ = true;
        if (st == "spinning" && state_ == "active") {      // someone else took the robot: the plan is gone
            RCLCPP_WARN(get_logger(), "A spin replaced the goal");
            goal_pose_.reset(); setState("idle");
        }
    }

    void initialPoseCallback(const geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr msg)
    {
        // This callback is used for visualizing planned path, for testing only
        geometry_msgs::msg::Pose2D pose2d;
        pose2d.x     = msg->pose.pose.position.x;
        pose2d.y     = msg->pose.pose.position.y;
        pose2d.theta = yawFromQuaternion(msg->pose.pose.orientation);

        robot_pose_ = pose2d;
        RCLCPP_INFO(this->get_logger(), "Received initial pose: (%.2f, %.2f, %.2f)",
                    pose2d.x, pose2d.y, pose2d.theta);

        // If we already have a goal, replan
        if (goal_pose_) planPath();
    }

    void goalCallback(const geometry_msgs::msg::PoseStamped& msg, bool exact)
    {
        if (!msg.header.frame_id.empty() && msg.header.frame_id != "map") {
            RCLCPP_ERROR(get_logger(), "Goal in frame '%s' ignored: use 'map'", msg.header.frame_id.c_str());
            return;
        }
        geometry_msgs::msg::Pose2D pose2d;
        pose2d.x     = msg.pose.position.x;
        pose2d.y     = msg.pose.position.y;
        pose2d.theta = yawFromQuaternion(msg.pose.orientation);
        goal_pose_ = pose2d;
        exact_ = exact;
        goal_stamp_ = rclcpp::Time(msg.header.stamp).nanoseconds();
        corrections_ = recoveries_ = restarts_ = 0;
        backing_off_ = false;
        no_path_since_ = never();
        RCLCPP_INFO(this->get_logger(), "Received goal %s: (%.2f, %.2f, %.2f)", exact ? "pose" : "point",
                    pose2d.x, pose2d.y, pose2d.theta);
        setState("active");

        if (pose_source_ == "tf") updateRobotPose();
        if (robot_pose_) planPath();
    }

    bool updateRobotPose()
    {
        try {
            const auto tf = tf_buffer_->lookupTransform("map", "base_footprint", tf2::TimePointZero);
            if (since(rclcpp::Time(tf.header.stamp)) > 0.8) return false;
            geometry_msgs::msg::Pose2D pose;
            pose.x     = tf.transform.translation.x;
            pose.y     = tf.transform.translation.y;
            pose.theta = yawFromQuaternion(tf.transform.rotation);
            robot_pose_ = pose;
            return true;
        } catch (tf2::TransformException& ex) {
            RCLCPP_WARN_THROTTLE(this->get_logger(), *get_clock(), 2000, "Robot pose TF map->base_footprint look up error: %s", ex.what());
            return false;
        }
    }

    // 10 Hz in tf mode
    void tick()
    {
        if (++status_ticks_ >= 5) setState(state_);        // 2 Hz
        if (state_ != "active" || !goal_pose_ || !updateRobotPose()) return;
        const auto& r = *robot_pose_;
        const auto& g = *goal_pose_;

        // Near enough to a point: done, without waiting for the controller to finish
        if (!exact_ && std::hypot(g.x - r.x, g.y - r.y) <= point_tolerance_) { finish("reached"); return; }
        if (controller_ == "stale_pose") return;           // it keeps the plan and goes on by itself

        if (isSet(no_path_since_)) {                       // no path last time: try again every second
            if (since(no_path_since_) > plan_timeout_) { RCLCPP_WARN(get_logger(), "No path to the goal"); finish("failed"); }
            else if (since(last_try_) > 1.0) planPath();
            return;
        }

        if (controller_ == "blocked") {
            if (since(blocked_since_) > 1.0) recover();
            return;
        }

        if (controller_ == "idle" && (saw_driving_ || since(sent_) > 1.0)) {
            if (since(idle_since_) < settle_time_ && saw_driving_) return;       // let it come to rest first
            controllerFinished();
            return;
        }

        if (backing_off_) return;
        if (distanceFromPlan(r) > off_path_distance_) {
            RCLCPP_INFO(get_logger(), "Replanning: %.0f cm off the path", 100 * distanceFromPlan(r));
            planPath();
        } else if (map_changed_ && planBlocked(r)) {
            RCLCPP_INFO(get_logger(), "Replanning: the new map blocks the path");
            planPath();
        }
        map_changed_ = false;
    }

    void controllerFinished()
    {
        const auto& r = *robot_pose_;
        const auto& g = *goal_pose_;
        if (backing_off_) { backing_off_ = false; planPath(); return; }
        const double d = std::hypot(g.x - r.x, g.y - r.y), a = std::fabs(angleDiff(g.theta, r.theta));
        const double left = plan_.poses.empty() ? 1e9 : std::hypot(plan_.poses.back().x - r.x, plan_.poses.back().y - r.y);
        if (!exact_) {
            if (left <= point_tolerance_) finish("reached");            // as near as the robot can get
            else if (++restarts_ <= 5) planPath();
            else finish("failed");
            return;
        }
        if (d <= pose_tolerance_ && a <= heading_tolerance_) {
            RCLCPP_INFO(get_logger(), "At the goal: %.1f cm, %.1f deg off", 100 * d, a * 180 / M_PI);
            finish("reached");
        } else if (++corrections_ <= 5) {
            RCLCPP_INFO(get_logger(), "Correction %d: %.1f cm, %.1f deg off", corrections_, 100 * d, a * 180 / M_PI);
            planPath();
        } else {
            RCLCPP_WARN(get_logger(), "Gave up correcting: %.1f cm, %.1f deg off", 100 * d, a * 180 / M_PI);
            finish(d <= 0.02 && a <= 0.06 ? "reached" : "failed");
        }
    }

    // The emergency stop holds. Back away a little, then plan again; the map rarely shows what is in the way, because
    // it only grows while the robot moves.
    void recover()
    {
        blocked_since_ = this->now();
        if (++recoveries_ > 4) { RCLCPP_WARN(get_logger(), "Still blocked"); finish("failed"); return; }
        const auto& r = *robot_pose_;
        const double step = recoveries_ % 2 ? -0.08 : 0.06;             // backwards first, then forwards
        geometry_msgs::msg::Pose2D p = r;
        p.x += step * std::cos(r.theta); p.y += step * std::sin(r.theta);
        RCLCPP_WARN(get_logger(), "Blocked: moving %.0f cm %s", 100 * std::fabs(step), step < 0 ? "back" : "forward");
        mbot_interfaces::msg::Pose2DArray path;
        path.poses.push_back(p);
        send(path);
        backing_off_ = true;
    }

    void finish(const std::string& st)
    {
        if (st == "failed") stopRobot();
        RCLCPP_INFO(get_logger(), "Goal %s.", st.c_str());
        goal_pose_.reset();
        setState(st);
    }

    void stopRobot()
    {
        plan_.poses.clear();
        waypoints_pub_->publish(plan_);
    }

    double distanceFromPlan(const geometry_msgs::msg::Pose2D& r) const
    {
        double best = 1e9;
        auto a = plan_from_;
        for (const auto& b : plan_.poses) {
            const double dx = b.x - a.x, dy = b.y - a.y, l2 = dx * dx + dy * dy;
            const double t = l2 > 0 ? std::clamp(((r.x - a.x) * dx + (r.y - a.y) * dy) / l2, 0.0, 1.0) : 0.0;
            best = std::min(best, std::hypot(r.x - a.x - t * dx, r.y - a.y - t * dy));
            a = b;
        }
        return best;
    }

    // Does the part of the plan still ahead come too close to a wall in the latest map?
    bool planBlocked(const geometry_msgs::msg::Pose2D& r) const
    {
        // Walk the plan backwards from the goal up to the point nearest to the robot
        std::vector<std::pair<double, double>> pts;
        auto a = plan_from_;
        for (const auto& b : plan_.poses) {
            const int n = std::max(1, static_cast<int>(std::ceil(std::hypot(b.x - a.x, b.y - a.y) / 0.02)));
            for (int i = 1; i <= n; ++i) pts.push_back({a.x + (b.x - a.x) * i / n, a.y + (b.y - a.y) * i / n});
            a = b;
        }
        size_t near = 0; double best = 1e9;
        for (size_t i = 0; i < pts.size(); ++i) {
            const double d = std::hypot(pts[i].first - r.x, pts[i].second - r.y);
            if (d < best) { best = d; near = i; }
        }
        for (size_t i = near; i < pts.size(); ++i) {
            if (std::hypot(pts[i].first - r.x, pts[i].second - r.y) < 0.15) continue;      // the safety layer's job
            const GridCell c = dist_grid_.worldToCell(pts[i].first, pts[i].second);
            if (dist_grid_.getDistance(c.x, c.y) < blocked_clearance_) return true;
        }
        return false;
    }

    // Planning
    void planPath()
    {
        last_try_ = this->now();
        if (!have_map_) {
            RCLCPP_WARN_THROTTLE(this->get_logger(), *get_clock(), 2000, "No map available yet");
            if (!isSet(no_path_since_)) no_path_since_ = this->now();
            return;
        }
        if (!robot_pose_ || !goal_pose_) return;

        mbot_interfaces::msg::Pose2DArray path;
        const auto t0 = std::chrono::steady_clock::now();
        if (!planner_.planPath(dist_grid_, *robot_pose_, *goal_pose_, path)) {
            RCLCPP_WARN(this->get_logger(), "Failed to plan path from (%.2f, %.2f) to (%.2f, %.2f)",
                        robot_pose_->x, robot_pose_->y, goal_pose_->x, goal_pose_->y);
            if (pose_source_ != "tf") { finish("failed"); return; }
            if (!isSet(no_path_since_)) { no_path_since_ = this->now(); stopRobot(); }
            return;
        }
        no_path_since_ = never();
        if (exact_) path.poses.back().theta = goal_pose_->theta;
        RCLCPP_INFO(get_logger(), "Path: %.2f m, %zu waypoints, ends %.0f cm from the goal, planned in %.0f ms",
                    planner_.pathLength(), path.poses.size(), 100 * planner_.goalError(),
                    std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count());
        send(path);
        publishPath(path);
    }

    void send(const mbot_interfaces::msg::Pose2DArray& path)
    {
        plan_ = path;
        plan_from_ = *robot_pose_;
        saw_driving_ = false;
        sent_ = this->now();
        waypoints_pub_->publish(path);
    }

    void publishPath(const mbot_interfaces::msg::Pose2DArray& path)
    {
        nav_msgs::msg::Path path_msg;
        path_msg.header.stamp = this->now();
        path_msg.header.frame_id = "map";

        for (const auto& pose2d : path.poses) {
            geometry_msgs::msg::PoseStamped pose_stamped;
            pose_stamped.header.stamp = this->now();
            pose_stamped.header.frame_id = "map";
            pose_stamped.pose.position.x = pose2d.x;
            pose_stamped.pose.position.y = pose2d.y;
            pose_stamped.pose.position.z = 0.0;
            pose_stamped.pose.orientation = quaternionFromYaw(pose2d.theta);

            path_msg.poses.push_back(pose_stamped);
        }

        path_pub_->publish(path_msg);
    }
};

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<NavigationNode>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
