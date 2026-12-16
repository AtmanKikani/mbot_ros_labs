// Frontier exploration for Checkpoint 3: picks a frontier, sends it to navigation_node, and returns to the start pose
// when nothing is left. Event 2 uses event2_mission, which adds the tags and the time limits.
#include "rclcpp/rclcpp.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "geometry_msgs/msg/pose2_d.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "std_msgs/msg/string.hpp"
#include <tf2_ros/transform_listener.h>
#include <tf2_ros/buffer.h>
#include <tf2/exceptions.h>
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

#include "frontier_explorer.hpp"
#include "obstacle_distance_grid.hpp"
#include "utils.hpp"

#include <cmath>
#include <memory>
#include <optional>
#include <sstream>

class ExplorationNode : public rclcpp::Node
{
public:
    ExplorationNode() : Node("exploration_node")
    {
        goal_pub_  = create_publisher<geometry_msgs::msg::PoseStamped>("/goal_point", 10);   // frontiers: near is enough
        home_pub_  = create_publisher<geometry_msgs::msg::PoseStamped>("/goal_pose", 10);    // the start: exactly
        map_sub_ = create_subscription<nav_msgs::msg::OccupancyGrid>("/map", rclcpp::QoS(rclcpp::KeepLast(1)).transient_local().reliable(),
            [this](const nav_msgs::msg::OccupancyGrid::SharedPtr msg) { dist_grid_.computeDistFromMap(*msg); have_map_ = true; });
        nav_sub_ = create_subscription<std_msgs::msg::String>("/nav_status", rclcpp::QoS(1).transient_local(),
            [this](const std_msgs::msg::String::SharedPtr msg) { std::istringstream s(msg->data); s >> nav_state_ >> nav_goal_; });
        timer_ = create_wall_timer(std::chrono::milliseconds(500), [this]() { timerCallback(); });
        tf_buffer_   = std::make_unique<tf2_ros::Buffer>(get_clock());
        tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);
    }

private:
    rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr map_sub_;
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr nav_sub_;
    rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr goal_pub_, home_pub_;
    rclcpp::TimerBase::SharedPtr timer_;
    std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
    std::shared_ptr<tf2_ros::TransformListener> tf_listener_;

    FrontierExplorer explorer_;
    ObstacleDistanceGrid dist_grid_;
    bool have_map_{false}, returning_{false}, done_{false};
    std::string nav_state_;
    int64_t nav_goal_{0}, goal_id_{0};
    std::optional<geometry_msgs::msg::Pose2D> origin_;
    std::optional<FrontierExplorer::Frontier> target_;
    int no_frontier_count_{0}, home_tries_{0};
    static constexpr int kNoFrontierRetry = 6;       // 3 s without a frontier before going home

    void timerCallback()
    {
        if (done_) return;
        if (!have_map_) { RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "Waiting for map..."); return; }
        geometry_msgs::msg::Pose2D robot;
        try {
            const auto tf = tf_buffer_->lookupTransform("map", "base_footprint", tf2::TimePointZero);
            robot.x = tf.transform.translation.x; robot.y = tf.transform.translation.y; robot.theta = yawFromQuaternion(tf.transform.rotation);
        } catch (tf2::TransformException& ex) {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "TF lookup failed: %s", ex.what()); return;
        }
        if (!origin_) { origin_ = robot; RCLCPP_INFO(get_logger(), "Origin: (%.2f, %.2f)", robot.x, robot.y); return; }

        const bool answered = nav_goal_ == goal_id_ && goal_id_ != 0;
        if (returning_) {
            if (answered && nav_state_ == "reached") { done_ = true; RCLCPP_INFO(get_logger(), "Returned to origin. Exploration complete."); }
            else if (answered && nav_state_ == "failed") {
                if (++home_tries_ > 5) { done_ = true; RCLCPP_ERROR(get_logger(), "Can't return to the origin"); }
                else publish(*origin_, home_pub_);
            }
            return;
        }

        const auto frontiers = explorer_.findFrontiers(robot, dist_grid_);
        if (target_) {
            if (answered && nav_state_ == "failed") { RCLCPP_WARN(get_logger(), "Goal failed, skipping this frontier"); explorer_.blacklist(target_->centre.x, target_->centre.y); target_.reset(); return; }
            const bool open = FrontierExplorer::isNear(frontiers, target_->centre.x, target_->centre.y, 0.35);
            if (answered && nav_state_ == "reached") { if (open && ++stuck_ >= 3) { explorer_.blacklist(target_->centre.x, target_->centre.y); stuck_ = 0; } target_.reset(); return; }
            if (open) return;                        // still driving there; once the lidar has seen it, pick the next one
        }
        if (frontiers.empty()) {
            if (++no_frontier_count_ < kNoFrontierRetry) return;
            RCLCPP_INFO(get_logger(), "Exploration done. Returning to origin.");
            returning_ = true; target_.reset(); publish(*origin_, home_pub_); return;
        }
        no_frontier_count_ = 0; target_ = frontiers.front();
        RCLCPP_INFO(get_logger(), "New goal: (%.2f, %.2f), frontier of %d cells, %zu left", target_->goal.x, target_->goal.y, target_->cells, frontiers.size());
        publish(target_->goal, goal_pub_);
    }
    int stuck_{0};

    void publish(const geometry_msgs::msg::Pose2D& goal, const rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr& pub)
    {
        geometry_msgs::msg::PoseStamped msg;
        msg.header.stamp = now(); msg.header.frame_id = "map"; goal_id_ = rclcpp::Time(msg.header.stamp).nanoseconds();
        msg.pose.position.x = goal.x; msg.pose.position.y = goal.y; msg.pose.orientation = quaternionFromYaw(goal.theta);
        pub->publish(msg);
    }
};

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<ExplorationNode>());
    rclcpp::shutdown();
    return 0;
}
