// Publishes a racing line made by scripts/event1_raceline.py (CSV: x,y,theta,kappa,v_ref) on /waypoints.
//   ros2 run mbot_nav raceline_publisher --ros-args -p file:=/path/line.csv
#include <cstdio>
#include <fstream>
#include <string>
#include "rclcpp/rclcpp.hpp"
#include "mbot_interfaces/msg/pose2_d_array.hpp"

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<rclcpp::Node>("raceline_publisher");
    const std::string file = node->declare_parameter<std::string>("file", "");
    std::ifstream in(file);
    mbot_interfaces::msg::Pose2DArray msg;
    for (std::string line; std::getline(in, line);) {
        geometry_msgs::msg::Pose2D p;
        if (std::sscanf(line.c_str(), "%lf,%lf,%lf", &p.x, &p.y, &p.theta) == 3) msg.poses.push_back(p);
    }
    if (msg.poses.size() < 20) {
        RCLCPP_FATAL(node->get_logger(), "no line in '%s' (set -p file:=<csv>)", file.c_str());
        rclcpp::shutdown();
        return 1;
    }
    auto pub = node->create_publisher<mbot_interfaces::msg::Pose2DArray>("/waypoints", rclcpp::QoS(1).transient_local());
    pub->publish(msg);
    RCLCPP_INFO(node->get_logger(), "Published %zu points from %s", msg.poses.size(), file.c_str());
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
