// Our SLAM: scan-to-map matching (common/scan_slam.hpp). Interfaces: mbot_nav/EVENT2_INTERFACES.md
//   mode:=slam      build a map from scratch; the first scan puts the robot at (0, 0, 0). /save_map writes it to run_dir
//   mode:=localize  load the map from run_dir, find the robot anywhere in it (no prior), then track it
// The particle-filter version handed in for Checkpoint 2 is slam_node_pf.
#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <nav_msgs/msg/path.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2_ros/transform_listener.h>
#include <cstdlib>
#include <filesystem>
#include <optional>
#include "common/scan_slam.hpp"
#include "common/utils.hpp"

class SlamNode final : public rclcpp::Node
{
public:
    SlamNode() : Node("mbot_slam_node"), slam_(declare_parameter<double>("map_size", 10.0), declare_parameter<double>("map_resolution", 0.02)),
                 tf_buffer_(get_clock()), tf_listener_(tf_buffer_), tf_out_(*this)
    {
        const std::string mode = declare_parameter<std::string>("mode", "slam");
        localize_ = mode == "localize";
        if (!localize_ && mode != "slam") throw std::invalid_argument("mode must be slam or localize");
        const char* home = std::getenv("HOME");
        dir_ = declare_parameter<std::string>("run_dir", std::string(home ? home : ".") + "/mbot_ros_labs/Competition/event2_runs/latest");
        center_offset_ = declare_parameter<double>("scan_center_offset", -1.0);
        slam_.max_range = declare_parameter<double>("max_range", slam_.max_range);
        slam_.clean_map = declare_parameter<bool>("clean_map", false); slam_.clean_copy = declare_parameter<bool>("clean_copy", false) && !localize_;

        const auto latched = rclcpp::QoS(1).transient_local();
        map_pub_ = create_publisher<nav_msgs::msg::OccupancyGrid>("/map", latched);
        if (slam_.clean_copy) clean_pub_ = create_publisher<nav_msgs::msg::OccupancyGrid>("/map_clean", latched);      // to look at, not to drive by
        status_pub_ = create_publisher<std_msgs::msg::String>("/slam_status", latched);
        pose_pub_ = create_publisher<geometry_msgs::msg::PoseWithCovarianceStamped>("/estimated_pose", 10);
        path_pub_ = create_publisher<nav_msgs::msg::Path>("/estimated_path", 10);
        odom_path_pub_ = create_publisher<nav_msgs::msg::Path>("/odom_path", 10);
        path_.header.frame_id = "map"; odom_path_.header.frame_id = "odom";

        if (localize_) {
            if (!slam_.load(dir_)) { RCLCPP_FATAL(get_logger(), "No usable map in %s", dir_.c_str()); throw std::runtime_error("map"); }
            slam_.setLocalizing(true); status("searching");
            RCLCPP_INFO(get_logger(), "Localising in the map from %s", dir_.c_str());
        } else RCLCPP_INFO(get_logger(), "Mapping. /save_map writes to %s", dir_.c_str());

        save_srv_ = create_service<std_srvs::srv::Trigger>("/save_map", [this](std_srvs::srv::Trigger::Request::SharedPtr, std_srvs::srv::Trigger::Response::SharedPtr r) {
            std::error_code ec; std::filesystem::create_directories(dir_, ec);
            r->success = !localize_ && slam_.started() && slam_.save(dir_);
            r->message = r->success ? dir_ : localize_ ? "localising: the saved map is kept" : "could not write the map to " + dir_;
            RCLCPP_INFO(get_logger(), "Save map: %s", r->message.c_str()); });
        scan_sub_ = create_subscription<sensor_msgs::msg::LaserScan>("/scan", rclcpp::SensorDataQoS().keep_last(3), [this](sensor_msgs::msg::LaserScan::ConstSharedPtr m) { onScan(*m); });
        tf_timer_ = create_wall_timer(std::chrono::milliseconds(20), [this] { broadcast(); });
        map_timer_ = create_wall_timer(std::chrono::milliseconds(500), [this] { publishMap(); });
    }

private:
    ScanSlam slam_; tf2_ros::Buffer tf_buffer_; tf2_ros::TransformListener tf_listener_; tf2_ros::TransformBroadcaster tf_out_;
    bool localize_{false}, tracking_{false}; std::string dir_, status_; double center_offset_{-1};
    std::optional<Pose2> map_odom_; rclcpp::Time last_good_{0, 0, RCL_ROS_TIME}; int bad_{0}, ambiguous_{0}, n_{0};
    std::optional<Pose2> found_; Pose2 found_odom_;
    nav_msgs::msg::Path path_, odom_path_;
    rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr map_pub_, clean_pub_;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_;
    rclcpp::Publisher<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr pose_pub_;
    rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_pub_, odom_path_pub_;
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr save_srv_;
    rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
    rclcpp::TimerBase::SharedPtr tf_timer_, map_timer_;

    void status(const std::string& s)
    {
        if (s == status_) return;
        status_ = s; std_msgs::msg::String m; m.data = s; status_pub_->publish(m);
        RCLCPP_INFO(get_logger(), "Status: %s", s.c_str());
    }

    Pose2 odomAt(const rclcpp::Time& t)       // waits up to 0.1 s for the odometry to arrive
    {
        const auto T = tf_buffer_.lookupTransform("odom", "base_footprint", t, rclcpp::Duration::from_seconds(0.1)).transform;
        return {T.translation.x, T.translation.y, yawFromQuaternion(T.rotation)};
    }

    void onScan(const sensor_msgs::msg::LaserScan& scan)
    {
        // The lidar driver stamps a scan before it starts to wait for it, and the scan ends about 43 ms before its message is
        // sent. So the scan's centre is at stamp + T/2 - 43 ms: +23 ms at our 7.6 Hz, about 0 at 10 Hz (measured 2026-12-16).
        const double T = scan.scan_time > 0.02 && scan.scan_time < 0.5 ? scan.scan_time : 0.13;
        const double off = center_offset_ >= 0 ? center_offset_ : std::clamp(T / 2 - 0.043, 0.0, 0.05);
        const rclcpp::Time center = rclcpp::Time(scan.header.stamp) + rclcpp::Duration::from_seconds(off);
        const auto half = rclcpp::Duration::from_seconds(T / 2);
        Pose2 a, c, b;
        try { b = odomAt(center + half); c = odomAt(center); a = odomAt(center - half); }
        catch (const tf2::TransformException& e) { RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "No odometry for this scan: %s", e.what()); return; }
        const auto pts = ScanSlam::deskew(scan.ranges.data(), scan.ranges.size(), a, c, b);

        if (localize_ && !tracking_) { search(pts, c); if (!tracking_) return; }
        else {
            const auto t = slam_.process(pts, c);
            bad_ = t.ok ? 0 : bad_ + 1;
            if (t.ok) last_good_ = now();
            if (bad_ == 1) RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000, "Scan not matched (%d points, %.0f%%): using odometry", t.inliers, 100 * t.inlier_fraction);
            if (bad_ > 15) { status("lost"); if (localize_) { tracking_ = false; found_.reset(); map_odom_.reset(); bad_ = 0; return; } }
            else if (t.ok) status(localize_ ? "localized" : "mapping");
        }
        const Pose2 x = slam_.pose(), inv = between(c, Pose2{});          // map->odom = pose * odom^-1
        map_odom_ = compose(x, inv);
        broadcast();
        geometry_msgs::msg::PoseWithCovarianceStamped p; p.header.stamp = center; p.header.frame_id = "map";
        p.pose.pose.position.x = x.x; p.pose.pose.position.y = x.y; p.pose.pose.orientation = quaternionFromYaw(x.th); pose_pub_->publish(p);
        if (++n_ % 4 == 0) { addTo(path_, x, center); path_pub_->publish(path_); addTo(odom_path_, c, center); odom_path_pub_->publish(odom_path_); }
    }

    void search(const std::vector<Pt2>& pts, const Pose2& odom)
    {
        const auto t0 = std::chrono::steady_clock::now(); const auto L = slam_.locate(pts);
        const double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
        RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 1000, "Search: (%.2f, %.2f) %.0f deg, runner-up %.1fx worse, %.0f%% on walls, %.0f ms%s", L.pose.x, L.pose.y, L.pose.th * 57.2958, L.margin, 100 * L.inlier_fraction, ms, L.ok ? "" : " -> not sure");
        if (!L.ok) { found_.reset(); if (++ambiguous_ >= 5) status("ambiguous"); return; }
        // Believe it once a second scan, moved along by odometry, gives the same answer
        if (found_) {
            const Pose2 e = between(compose(*found_, between(found_odom_, odom)), L.pose);
            if (std::hypot(e.x, e.y) < 0.05 && std::fabs(e.th) < 0.05) { slam_.setPose(L.pose, odom); tracking_ = true; last_good_ = now(); bad_ = ambiguous_ = 0; status("localized"); return; }
        }
        found_ = L.pose; found_odom_ = odom;
    }

    // Stamped 50 ms ahead, so that a lookup of the newest pose uses the newest odometry. Stops when matching stops.
    void broadcast()
    {
        if (!map_odom_ || (now() - last_good_).seconds() > 1.0) return;
        geometry_msgs::msg::TransformStamped t; t.header.stamp = now() + rclcpp::Duration::from_seconds(0.05); t.header.frame_id = "map"; t.child_frame_id = "odom";
        t.transform.translation.x = map_odom_->x; t.transform.translation.y = map_odom_->y; t.transform.rotation = quaternionFromYaw(map_odom_->th);
        tf_out_.sendTransform(t);
    }

    void publishMap()
    {
        if (!localize_ && !slam_.started()) return;
        const auto& g = slam_.grid(); nav_msgs::msg::OccupancyGrid m; m.header.frame_id = "map"; m.header.stamp = now();
        m.info.resolution = g.getResolution(); m.info.width = g.getWidth(); m.info.height = g.getHeight();
        m.info.origin.position.x = g.getOriginX(); m.info.origin.position.y = g.getOriginY(); m.info.origin.orientation.w = 1.0;
        m.data = slam_.clean_map ? slam_.picture() : g.getOccupancyGrid(); map_pub_->publish(m);
        if (clean_pub_) { m.data = slam_.picture(); clean_pub_->publish(m); }
    }

    static void addTo(nav_msgs::msg::Path& path, const Pose2& x, const rclcpp::Time& t)
    {
        geometry_msgs::msg::PoseStamped p; p.header.frame_id = path.header.frame_id; p.header.stamp = t; path.header.stamp = t;
        p.pose.position.x = x.x; p.pose.position.y = x.y; p.pose.orientation = quaternionFromYaw(x.th); path.poses.push_back(p);
    }
};

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    try { rclcpp::spin(std::make_shared<SlamNode>()); }
    catch (const std::exception& e) { RCLCPP_FATAL(rclcpp::get_logger("mbot_slam_node"), "%s", e.what()); rclcpp::shutdown(); return 1; }
    rclcpp::shutdown();
    return 0;
}
