// Event 1 path (class announcement 2026-12-13): from Start, facing the first leg:
//   right 2 ft, up 2, right 2, down 2, right 2, up 4, left 6, down 4 -> End = Start.
// 24 ft = 7.32 m, 7 right-angle turns (5 left, 2 right), net CCW. Image:
// ~/mbot_ros_labs/Competition/event1_path_announced_20261213.png
//
//   ros2 run mbot_nav event1_publisher                       # one loop, end facing the start heading
//   ros2 run mbot_nav event1_publisher --ros-args -p loops:=2 -p final_theta_deg:=-90.0
#include <cmath>
#include <vector>
#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/pose2_d.hpp"
#include "mbot_interfaces/msg/pose2_d_array.hpp"

class Event1Publisher : public rclcpp::Node {
public:
    Event1Publisher() : Node("event1_publisher") {
        pub_ = this->create_publisher<mbot_interfaces::msg::Pose2DArray>(
            "/waypoints", rclcpp::QoS(1).transient_local());
        const int loops = this->declare_parameter<int>("loops", 1);
        const double scale = this->declare_parameter<double>("scale", 1.0);   // < 1 for a small practice copy
        // Heading at the end. 0 = facing the first leg again (as at the start); -90 = as the last leg arrives.
        const double final_deg = this->declare_parameter<double>("final_theta_deg", 0.0);

        const double ft = 0.3048 * scale;
        // (x, y) in ft, robot frame at Start: x along the first leg, y to its left
        const std::vector<std::pair<double, double>> pts = {
            {2, 0}, {2, 2}, {4, 2}, {4, 0}, {6, 0}, {6, 4}, {0, 4}, {0, 0}};
        mbot_interfaces::msg::Pose2DArray msg;
        double px = 0.0, py = 0.0;
        for (int l = 0; l < loops; ++l) {
            for (const auto& p : pts) {
                const double x = p.first * ft, y = p.second * ft;
                msg.poses.push_back(pose(x, y, std::atan2(y - py, x - px)));
                px = x; py = y;
            }
        }
        msg.poses.back().theta = final_deg * M_PI / 180.0;
        pub_->publish(msg);
        RCLCPP_INFO(this->get_logger(), "Published Event 1 path: %d loop(s), %zu poses, %.2f m per loop, final heading %.0f deg",
                    loops, msg.poses.size(), 24 * ft, final_deg);
    }

private:
    rclcpp::Publisher<mbot_interfaces::msg::Pose2DArray>::SharedPtr pub_;
    static geometry_msgs::msg::Pose2D pose(double x, double y, double theta) {
        geometry_msgs::msg::Pose2D p; p.x = x; p.y = y; p.theta = theta; return p;
    }
};

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<Event1Publisher>());
    rclcpp::shutdown();
    return 0;
}
