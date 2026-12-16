// Event 2 mission. See EVENT2_INTERFACES.md.
//   mode:=map     explore the maze, find the tags, return to the start, save map and tags (Level 1)
//   mode:=patrol  wait until localised in the saved map, visit the tags in ID order with a full turn at each, return (Level 3)
//
// The mission is written as ordinary step-by-step code in its own thread; every step has a timeout. The ROS callbacks run
// in another thread and only store the newest data.
#include <rclcpp/rclcpp.hpp>
#include <apriltag_msgs/msg/april_tag_detection_array.hpp>
#include <geometry_msgs/msg/pose_array.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <std_msgs/msg/empty.hpp>
#include <std_msgs/msg/float64.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include <atomic>
#include <algorithm>
#include <cstdarg>
#include <deque>
#include <filesystem>
#include <fstream>
#include <functional>
#include <memory>
#include <mutex>
#include <set>
#include <sstream>
#include <thread>

#include "camera_coverage.hpp"
#include "frontier_explorer.hpp"
#include "tag_map.hpp"
#include "utils.hpp"

using geometry_msgs::msg::Pose2D;
using Grid = std::shared_ptr<const ObstacleDistanceGrid>;

class Event2Mission : public rclcpp::Node
{
public:
    Event2Mission() : Node("event2_mission")
    {
        mode_ = declare_parameter<std::string>("mode", "map");
        if (mode_ != "map" && mode_ != "patrol") throw std::invalid_argument("mode must be 'map' or 'patrol'");
        const char* home = std::getenv("HOME");
        run_dir_ = declare_parameter<std::string>("run_dir", std::string(home ? home : ".") + "/mbot_ros_labs/Competition/event2_runs/latest");
        auto pd = [this](const char* n, double& v) { v = declare_parameter<double>(n, v); };
        expected_tags_ = declare_parameter<int>("expected_tags", 4);
        pd("map_limit", map_limit_);              pd("patrol_limit", patrol_limit_);
        pd("start_delay", start_delay_);          pd("drive_speed", drive_speed_);
        pd("goal_timeout", goal_timeout_);        pd("return_margin", return_margin_);
        pd("home_xy", home_xy_);                  pd("home_deg", home_deg_);
        pd("robot_clearance", explorer_.robot_clearance);
        explorer_.min_cluster_cells = declare_parameter<int>("min_frontier_cells", explorer_.min_cluster_cells);
        pd("sweep_gain", sweep_gain_);            pd("search_gain", search_gain_);
        pd("camera_half_view", cover_.half_view); pd("camera_range", cover_.range_max);
        pd("visit_distance", visit_distance_);    pd("visit_turn_deg", visit_turn_deg_);
        pd("camera_offset", cam_offset_);         pd("see_turn_rate", see_turn_rate_);
        exposure_us_ = declare_parameter<int>("exposure_us", 0);
        cover_.plan_range = std::min(cover_.plan_range, 0.9 * cover_.range_max);
        std::filesystem::create_directories(run_dir_);

        const auto latched = rclcpp::QoS(1).transient_local();
        goal_pose_pub_  = create_publisher<geometry_msgs::msg::PoseStamped>("/goal_pose", 10);
        goal_point_pub_ = create_publisher<geometry_msgs::msg::PoseStamped>("/goal_point", 10);
        cancel_pub_     = create_publisher<std_msgs::msg::Empty>("/goal_cancel", 10);
        spin_pub_       = create_publisher<std_msgs::msg::Float64>("/spin_request", 10);
        tags_pub_       = create_publisher<geometry_msgs::msg::PoseArray>("/tag_obstacles", latched);
        look_pub_       = create_publisher<std_msgs::msg::Float64>("/look_request", 10);
        save_map_       = create_client<std_srvs::srv::Trigger>("/save_map");

        map_sub_ = create_subscription<nav_msgs::msg::OccupancyGrid>("/map", rclcpp::QoS(1).transient_local().reliable(),
            [this](nav_msgs::msg::OccupancyGrid::ConstSharedPtr m) {
                auto g = std::make_shared<ObstacleDistanceGrid>(); g->computeDistFromMap(*m);
                std::lock_guard<std::mutex> l(m_); grid_ = g; ++map_count_;
            });
        slam_sub_ = create_subscription<std_msgs::msg::String>("/slam_status", latched,
            [this](std_msgs::msg::String::ConstSharedPtr m) { std::lock_guard<std::mutex> l(m_); slam_ = m->data; });
        ctrl_sub_ = create_subscription<std_msgs::msg::String>("/controller_status", latched,
            [this](std_msgs::msg::String::ConstSharedPtr m) { std::lock_guard<std::mutex> l(m_); ctrl_ = m->data; });
        nav_sub_ = create_subscription<std_msgs::msg::String>("/nav_status", latched,
            [this](std_msgs::msg::String::ConstSharedPtr m) {
                std::istringstream s(m->data); std::string st; int64_t id = 0; s >> st >> id;
                std::lock_guard<std::mutex> l(m_); nav_ = st; nav_goal_ = id;
            });
        det_sub_ = create_subscription<apriltag_msgs::msg::AprilTagDetectionArray>("/detections", rclcpp::QoS(10),
            [this](apriltag_msgs::msg::AprilTagDetectionArray::ConstSharedPtr m) {
                std::lock_guard<std::mutex> l(m_); last_detection_ = now().seconds(); pending_.push_back(m);
                if (pending_.size() > 30) pending_.pop_front();
            });
        tf_   = std::make_shared<tf2_ros::Buffer>(get_clock());
        tfl_  = std::make_shared<tf2_ros::TransformListener>(*tf_);
        timer_ = rclcpp::create_timer(this, get_clock(), rclcpp::Duration::from_seconds(0.05), [this]() { processDetections(); });
        if (exposure_us_ > 0) {
            camera_ = std::make_shared<rclcpp::AsyncParametersClient>(this, "/camera");
            exposure_timer_ = create_wall_timer(std::chrono::milliseconds(300), [this]() { setExposure(); });
        }
    }

    void run()
    {
        while (rclcpp::ok() && now().nanoseconds() == 0) std::this_thread::sleep_for(std::chrono::milliseconds(50));   // simulated time not started
        bool ok = false;
        try { ok = (mode_ == "map") ? mapRun() : patrolRun(); }
        catch (const Stop& s) { say("ABORTED: %s", s.why.c_str()); cancel(); }
        if (mode_ == "map") writeTags();
        summary(ok);
    }

private:
    struct Stop { std::string why; };
    enum class Nav { REACHED, FAILED, TIMEOUT, INTERRUPTED };
    static const char* name(Nav n) { return n == Nav::REACHED ? "reached" : n == Nav::FAILED ? "failed" : n == Nav::TIMEOUT ? "timed out" : "interrupted"; }

    // ---- parameters ----
    std::string mode_, run_dir_;
    int    expected_tags_ = 4;
    double map_limit_ = 330, patrol_limit_ = 240;  // s, including the way back
    double start_delay_ = 2.0;        // s standing still first: SLAM averages its first scans
    double drive_speed_ = 0.18;       // m/s, average including turns, for planning the way back in time
    double goal_timeout_ = 45;        // s for one goal
    double return_margin_ = 25;       // s kept for the final approach
    double home_xy_ = 0.010, home_deg_ = 3.0;      // m, deg: good enough at the start pose (the rules allow 0.03 and 15)
    double sweep_gain_ = 1.2;         // m of unseen wall around the robot worth a look while exploring (0 = never)
    double search_gain_ = 0.12;       // m of unseen wall worth a trip when tags are missing (a tag is 0.09 m wide)
    double visit_distance_ = 0.30;    // m from camera to tag
    double visit_turn_deg_ = 375;     // deg: a full turn plus a margin
    double see_turn_rate_ = 0.65;     // rad/s: a wall only counts as seen by the camera below this turning speed
    int    exposure_us_ = 0;          // camera shutter time in microseconds, 0 = leave it automatic
    double cam_offset_ = 0.0575;      // m, camera ahead of the axle (URDF); read from TF once tags are seen

    // ---- data from callbacks, guarded by m_ ----
    std::mutex m_;
    Grid grid_; long map_count_ = 0;
    std::string slam_, ctrl_, nav_; int64_t nav_goal_ = 0;
    double last_detection_ = -1e9;
    std::deque<apriltag_msgs::msg::AprilTagDetectionArray::ConstSharedPtr> pending_;
    TagMap tags_; CameraCoverage cover_;
    std::map<int, std::pair<double, double>> in_view_;        // id -> time, camera distance of the newest reading
    size_t confirmed_count_ = 0;

    // ---- mission thread only ----
    FrontierExplorer explorer_;
    double t0_ = 0, limit_ = 0; int goals_ = 0, goal_fails_ = 0, sweeps_ = 0, visits_ = 0; bool second_look_ = false, home_ok_ = false, saved_ok_ = false, lost_once_ = false;
    int64_t goal_id_ = 0; Pose2D home_err_; std::vector<int> visited_, missed_;

    rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr goal_pose_pub_, goal_point_pub_;
    rclcpp::Publisher<std_msgs::msg::Empty>::SharedPtr cancel_pub_;
    rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr spin_pub_, look_pub_;
    rclcpp::Publisher<geometry_msgs::msg::PoseArray>::SharedPtr tags_pub_;
    rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr save_map_;
    rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr map_sub_;
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr slam_sub_, ctrl_sub_, nav_sub_;
    rclcpp::Subscription<apriltag_msgs::msg::AprilTagDetectionArray>::SharedPtr det_sub_;
    std::shared_ptr<tf2_ros::Buffer> tf_; std::shared_ptr<tf2_ros::TransformListener> tfl_;
    rclcpp::TimerBase::SharedPtr timer_, exposure_timer_;
    std::shared_ptr<rclcpp::AsyncParametersClient> camera_; std::atomic<int> exposure_step_{0}; bool exposure_asked_ = false; int exposure_tries_ = 0;

    // ================================================================ helpers
    double t() { return now().seconds(); }
    double elapsed() { return t0_ > 0 ? t() - t0_ : 0.0; }
    void say(const char* fmt, ...) __attribute__((format(printf, 2, 3)))
    {
        char b[400]; va_list a; va_start(a, fmt); std::vsnprintf(b, sizeof b, fmt, a); va_end(a);
        RCLCPP_INFO(get_logger(), "[%5.1f s] %s", elapsed(), b);
    }
    void rest(double s)
    {
        if (!rclcpp::ok()) throw Stop{"shut down"};
        get_clock()->sleep_for(rclcpp::Duration::from_seconds(s));
    }
    Grid grid() { std::lock_guard<std::mutex> l(m_); return grid_; }
    std::string slam() { std::lock_guard<std::mutex> l(m_); return slam_; }
    std::string ctrl() { std::lock_guard<std::mutex> l(m_); return ctrl_; }
    bool cameraAlive() { std::lock_guard<std::mutex> l(m_); return now().seconds() - last_detection_ < 2.0; }
    int tagCount() { std::lock_guard<std::mutex> l(m_); return static_cast<int>(tags_.confirmed().size()); }
    bool needTags() { return tagCount() < expected_tags_; }
    std::vector<std::pair<double, double>> tagPoints() { std::lock_guard<std::mutex> l(m_); std::vector<std::pair<double, double>> o; for (const auto& e : tags_.confirmed()) o.emplace_back(e.x, e.y); return o; }

    static Pose2D flat(const geometry_msgs::msg::Transform& q) { Pose2D p; p.x = q.translation.x; p.y = q.translation.y; p.theta = yawFromQuaternion(q.rotation); return p; }
    bool pose(Pose2D& p)
    {
        try {
            const auto q = tf_->lookupTransform("map", "base_footprint", tf2::TimePointZero);
            p = flat(q.transform); return t() - rclcpp::Time(q.header.stamp).seconds() < 0.5;
        } catch (const tf2::TransformException&) { return false; }
    }
    bool odomYaw(double& a)
    {
        try { a = yawFromQuaternion(tf_->lookupTransform("odom", "base_footprint", tf2::TimePointZero).transform.rotation); return true; }
        catch (const tf2::TransformException&) { return false; }
    }
    // Current pose; waits out short gaps, one spin if SLAM is lost, gives up after 40 s
    Pose2D where()
    {
        Pose2D p; const double a = t(); bool spun = false;
        while (!pose(p) || slam() == "lost") {
            if (t() - a > 40) throw Stop{"no valid pose for 40 s (SLAM: " + slam() + ")"};
            if (t() - a > 8 && !spun) { say("no valid pose for 8 s (SLAM: %s), turning once", slam().c_str()); lost_once_ = spun = true; spin(2 * M_PI); }
            rest(0.1);
        }
        return p;
    }
    // The automatic shutter stays open for about 20-27 ms in the lab: 9-13 pixels of blur at 0.8 rad/s, and no tag can be read.
    // camera_ros ignores a fixed time given at its start, so it is set here: first manual mode, then the time. The gain stays automatic.
    // 8333 us is one flicker period of lamps on 60 Hz mains, so pictures get no bright and dark bands.
    void setExposure()
    {
        if (exposure_step_ >= 2) { exposure_timer_->cancel(); return; }
        if (exposure_asked_ && ++exposure_tries_ % 10) return;               // ask again every 3 s
        if (!camera_->service_is_ready()) return;
        exposure_asked_ = true; const int step = exposure_step_;
        camera_->set_parameters({step == 0 ? rclcpp::Parameter("ExposureTimeMode", 1) : rclcpp::Parameter("ExposureTime", exposure_us_)},
            [this, step](std::shared_future<std::vector<rcl_interfaces::msg::SetParametersResult>> f) {
                const auto r = f.get(); exposure_asked_ = false; exposure_tries_ = 0;
                if (r.empty() || !r[0].successful) { say("camera refused the exposure: %s", r.empty() ? "no answer" : r[0].reason.c_str()); return; }
                if (exposure_step_ == step) exposure_step_ = step + 1;
                if (exposure_step_ == 2 && step == 1) say("camera exposure fixed at %.1f ms", exposure_us_ / 1000.0);
            });
    }
    bool waitForCamera(double most)
    {
        for (const double a = t(); !cameraAlive() || (exposure_us_ > 0 && exposure_step_ < 2); rest(0.1))
            if (t() - a > most) { say("WARNING: %s", cameraAlive() ? "the camera exposure could not be set, tags will blur" : "no camera pictures"); break; }
        return cameraAlive();
    }
    void freshMap() { long n; { std::lock_guard<std::mutex> l(m_); n = map_count_; } const double a = t(); while (t() - a < 2.0) { { std::lock_guard<std::mutex> l(m_); if (map_count_ > n) return; } rest(0.05); } }

    double homeDistance(const Pose2D& p)
    {
        const auto g = grid(); ReachMap r; if (!g || !r.build(*g, p.x, p.y, 0.14)) return std::hypot(p.x, p.y) * 2;
        const float d = r.near(*g, 0, 0, 0.15); return std::isfinite(d) ? d : 2 * std::hypot(p.x, p.y);
    }
    double timeLeft(const Pose2D& p) { return limit_ - elapsed() - homeDistance(p) / drive_speed_ - return_margin_; }

    // ================================================================ driving
    void cancel()
    {
        cancel_pub_->publish(std_msgs::msg::Empty()); goal_id_ = 0;
        const double a = now().seconds();
        while (rclcpp::ok() && now().seconds() - a < 1.5) { get_clock()->sleep_for(rclcpp::Duration::from_seconds(0.1)); if (ctrl() != "driving") break; }
    }

    Nav drive(const Pose2D& g, bool exact, double timeout, const std::function<bool()>& stop = nullptr)
    {
        geometry_msgs::msg::PoseStamped m; m.header.frame_id = "map"; m.pose.position.x = g.x; m.pose.position.y = g.y; m.pose.orientation = quaternionFromYaw(g.theta);
        auto send = [&]() { m.header.stamp = now(); goal_id_ = rclcpp::Time(m.header.stamp).nanoseconds(); (exact ? goal_pose_pub_ : goal_point_pub_)->publish(m); };
        send(); ++goals_;
        double a = t(), sent = a, blocked = -1, stuck = a, checked = a; int resend = 0; Pose2D p, q; pose(q);
        auto fail = [&](Nav n, const char* why) { say("goal (%.2f, %.2f) %s: %s", g.x, g.y, name(n), why); ++goal_fails_; cancel(); rest(0.3); return n; };
        while (true) {
            rest(0.05);
            std::string nav; int64_t id; { std::lock_guard<std::mutex> l(m_); nav = nav_; id = nav_goal_; }
            if (!pose(p) || slam() == "lost") { const double b = t(); where(); const double gap = t() - b; a += gap; sent += gap; stuck = t(); if (gap > 5) return fail(Nav::FAILED, "pose was lost on the way"); continue; }
            if (id == goal_id_) {
                if (nav == "reached") return Nav::REACHED;
                if (nav == "failed") return fail(Nav::FAILED, "navigation found no way");
            } else if (t() - sent > 3) {
                if (++resend > 2) return fail(Nav::FAILED, "navigation doesn't answer");
                sent = t(); send();
            }
            if (ctrl() == "blocked") { if (blocked < 0) blocked = t(); if (t() - blocked > 8) return fail(Nav::FAILED, "emergency stop held for 8 s"); }
            else blocked = -1;
            if (std::hypot(p.x - q.x, p.y - q.y) > 0.03 || std::fabs(angleDiff(p.theta, q.theta)) > 0.1) { q = p; stuck = t(); }
            if (t() - stuck > 12) return fail(Nav::FAILED, "no movement for 12 s");
            if (t() - a > timeout) return fail(Nav::TIMEOUT, "too slow");
            if (stop && t() - checked > 0.5) { checked = t(); if (stop()) return Nav::INTERRUPTED; }
        }
    }

    // Turn on the spot. Measured with odometry, and topped up if the controller stopped short.
    // look: slowly, so that the camera can read tags on the way
    bool spin(double angle, bool look = false)
    {
        cancel(); double last, sum = 0;
        for (double a = t(); !odomYaw(last);) { if (t() - a > 3) { say("no odometry: can't turn"); return false; } rest(0.1); }
        for (int k = 0; k < 3 && std::fabs(angle - sum) > 0.09; ++k) {
            std_msgs::msg::Float64 m; m.data = angle - sum; (look ? look_pub_ : spin_pub_)->publish(m);
            const double a = t(), most = std::fabs(m.data) / 0.25 + 4; double quiet = a;
            while (t() - a < most) {
                rest(0.05); double y; if (!odomYaw(y)) continue;
                const double d = angleDiff(y, last); last = y; sum += d;
                if (std::fabs(d) > 0.004 || ctrl() == "spinning") quiet = t();
                if (t() - quiet > (t() - a < 2.5 ? 2.0 : 0.4)) break;
            }
        }
        const bool ok = std::fabs(angle - sum) <= 0.09;
        if (!ok) { say("turned %.0f of %.0f deg", sum * 180 / M_PI, angle * 180 / M_PI); cancel(); }
        return ok;
    }

    // Look at every unseen wall around the robot with the smallest turn
    void sweep(const char* why)
    {
        const Pose2D p = where(); std::vector<double> dirs; double gain, turn;
        { const auto g = grid(); std::lock_guard<std::mutex> l(m_); gain = cover_.gain(*g, p.x, p.y, cam_offset_, &dirs); turn = cover_.sweepAngle(dirs, p.theta); }
        if (std::fabs(turn) > 0.1) { say("%s: %.1f m of wall not seen by the camera here, turning %.0f deg", why, gain, turn * 180 / M_PI); spin(turn, true); ++sweeps_; }
        rest(0.3);
        const auto g = grid(); const Pose2D q = where(); std::lock_guard<std::mutex> l(m_); cover_.giveUp(*g, q.x, q.y);
    }
    double gainHere(const Pose2D& p) { const auto g = grid(); std::lock_guard<std::mutex> l(m_); return cover_.gain(*g, p.x, p.y, cam_offset_); }

    // ================================================================ tags
    void processDetections()
    {
        std::lock_guard<std::mutex> l(m_);
        while (!pending_.empty()) {
            const auto m = pending_.front(); const rclcpp::Time st(m->header.stamp); const tf2::TimePoint when = tf2_ros::fromMsg(m->header.stamp);
            geometry_msgs::msg::TransformStamped cam, base, before;
            try {
                cam    = tf_->lookupTransform("map", m->header.frame_id, when);
                base   = tf_->lookupTransform("map", "base_footprint", when);
                before = tf_->lookupTransform("odom", "base_footprint", when - std::chrono::milliseconds(100));
                const auto od = tf_->lookupTransform("odom", "base_footprint", when);
                before.transform.translation.z = angleDiff(yawFromQuaternion(od.transform.rotation), yawFromQuaternion(before.transform.rotation)) / 0.1;
            } catch (const tf2::TransformException&) {
                if (now().seconds() - st.seconds() < 0.6) return;       // the pose for this picture may still be on its way
                pending_.pop_front(); continue;
            }
            const Pose2D c = flat(cam.transform), b = flat(base.transform); const double w = before.transform.translation.z;
            cam_offset_ = std::clamp(std::hypot(c.x - b.x, c.y - b.y), 0.0, 0.2);
            bool waiting = false; std::vector<TagSighting> got;
            for (const auto& d : m->detections) if (!readTag(*m, d, cam, b, c, w, when, got)) waiting = true;
            if (waiting && now().seconds() - st.seconds() < 0.6) return;
            pending_.pop_front();
            if (grid_ && std::fabs(w) < see_turn_rate_) cover_.mark(*grid_, c.x, c.y, b.theta);
            for (const auto& s : got) {
                if (grid_ && !gridtools::lineOfSight(*grid_, s.cam_x, s.cam_y, s.x, s.y, 0.10)) continue;   // behind a wall: wrong scale
                if (s.range < 0.75 * tags_.range_max || std::fabs(w) < 0.3) tags_.add(s);
                in_view_[s.id] = {now().seconds(), s.range};
            }
            const auto list = tags_.confirmed();
            if (list.size() != confirmed_count_) {
                confirmed_count_ = list.size(); std::string ids; for (const auto& e : list) ids += " " + std::to_string(e.id);
                say("%zu tags confirmed:%s", list.size(), ids.c_str());
                if (mode_ == "map") tags_.save(run_dir_ + "/tags.csv");
                publishObstacles(list);
            }
        }
    }

    // False if the tag's transform hasn't arrived yet
    bool readTag(const apriltag_msgs::msg::AprilTagDetectionArray& all, const apriltag_msgs::msg::AprilTagDetection& d, const geometry_msgs::msg::TransformStamped& cam,
                 const Pose2D& b, const Pose2D& c, double w, const tf2::TimePoint& when, std::vector<TagSighting>& out)
    {
        if (d.id < tags_.id_min || d.id > tags_.id_max || d.hamming > 0) return true;
        if (d.id == 10)                                                  // inner tag of tag 1?
            for (const auto& o : all.detections) if (o.id == 1) {
                double x[4], y[4]; for (int k = 0; k < 4; ++k) { x[k] = o.corners[k].x; y[k] = o.corners[k].y; }
                if (TagMap::inside(d.centre.x, d.centre.y, x, y)) return true;
            }
        const std::string id = std::to_string(d.id); geometry_msgs::msg::TransformStamped r; bool found = false;
        for (const std::string& f : {"tag_" + id, d.family + ":" + id, "tag" + d.family + ":" + id}) {
            try { r = tf_->lookupTransform(all.header.frame_id, f, when); found = true; break; } catch (const tf2::TransformException&) {}
        }
        if (!found) return false;
        tf2::Transform A, B; tf2::fromMsg(cam.transform, A); tf2::fromMsg(r.transform, B);
        const tf2::Transform T = A * B; tf2::Vector3 n = T.getBasis().getColumn(2);        // the tag's normal, either way round
        const tf2::Vector3 to = A.getOrigin() - T.getOrigin();
        if (n.dot(to) < 0) n = -n;                                                          // make it point to the camera
        TagSighting s; s.id = d.id; s.x = T.getOrigin().x(); s.y = T.getOrigin().y(); s.yaw = std::atan2(n.y(), n.x());
        s.cam_x = c.x; s.cam_y = c.y; s.cam_yaw = b.theta; s.range = std::hypot(to.x(), to.y()); s.turn_rate = w;
        s.incidence = std::fabs(angleDiff(s.yaw, std::atan2(to.y(), to.x())));
        out.push_back(s); return true;
    }
    void publishObstacles(const std::vector<TagEstimate>& list)
    {
        geometry_msgs::msg::PoseArray a; a.header.frame_id = "map"; a.header.stamp = now();
        for (const auto& e : list) { geometry_msgs::msg::Pose p; p.position.x = e.x; p.position.y = e.y; p.orientation = quaternionFromYaw(e.yaw); a.poses.push_back(p); }
        tags_pub_->publish(a);
    }
    void writeTags()
    {
        std::lock_guard<std::mutex> l(m_); const auto list = tags_.confirmed();
        if (!tags_.save(run_dir_ + "/tags.csv")) say("ERROR: could not write %s/tags.csv", run_dir_.c_str());
        for (const auto& e : list) say("tag %d at (%.3f, %.3f) facing %.0f deg, %d readings, spread %.1f cm", e.id, e.x, e.y, e.yaw * 180 / M_PI, e.count, 100 * e.spread);
    }

    // Places from which the camera looks at a tag from about `dist`, best first
    std::vector<Pose2D> viewSpots(const TagEstimate& e, const Pose2D& from, double dist, double most)
    {
        const auto g = grid(); std::vector<std::pair<double, Pose2D>> v; ReachMap r;
        if (!g || !r.build(*g, from.x, from.y, explorer_.robot_clearance - 0.005, tagPoints())) return {};
        for (double d = std::max(0.20, dist - 0.10); d <= most + 1e-6; d += 0.03) for (int k = -10; k <= 10; ++k) {
            const double off = k * 5 * M_PI / 180, a = e.yaw + off, cx = e.x + d * std::cos(a), cy = e.y + d * std::sin(a);
            Pose2D p; p.theta = wrapToPi(a + M_PI); p.x = cx - cam_offset_ * std::cos(p.theta); p.y = cy - cam_offset_ * std::sin(p.theta);
            const float path = r.at(*g, p.x, p.y);
            if (!std::isfinite(path) || !gridtools::lineOfSight(*g, cx, cy, e.x, e.y, 0.10)) continue;
            const double room = std::min(0.30f, g->getDistance(gridtools::cellX(*g, p.x), gridtools::cellY(*g, p.y)));
            v.emplace_back(2.0 * std::fabs(d - dist) + 0.3 * std::fabs(off) + 2.0 * (0.30 - room) + 0.05 * path, p);
        }
        std::sort(v.begin(), v.end(), [](const auto& a, const auto& b) { return a.first < b.first; });
        std::vector<Pose2D> out;                                       // keep spots that differ
        for (const auto& [c, p] : v) if (std::none_of(out.begin(), out.end(), [&, q = p](const Pose2D& o) { return std::hypot(o.x - q.x, o.y - q.y) < 0.10; })) out.push_back(p);
        return out;
    }
    bool sees(int id, double within) { std::lock_guard<std::mutex> l(m_); const auto i = in_view_.find(id); return i != in_view_.end() && now().seconds() - i->second.first < 0.8 && i->second.second < within; }

    // ================================================================ mapping run
    void waitForStart()
    {
        say("mode %s, run_dir %s: waiting for map and pose", mode_.c_str(), run_dir_.c_str());
        const double a = t(); Pose2D p;
        while (!pose(p) || !grid()) { if (t() - a > 60) throw Stop{"no map or pose after 60 s: are SLAM and the lidar running?"}; rest(0.1); }
    }

    void explore()
    {
        int empty = 0, fails = 0, standing = 0, rounds = 0; bool second = false; double lx = 1e9, ly = 1e9;
        while (true) {
            const Pose2D p = where();
            if (timeLeft(p) < 0) { say("time to go back: exploration stopped early"); return; }
            if (++rounds > 200 || fails >= 10) { say("exploration stopped: %d rounds, %d failures in a row", rounds, fails); return; }
            if (sweep_gain_ > 0 && needTags() && cameraAlive() && gainHere(p) > sweep_gain_) { sweep("exploring"); continue; }
            const auto g = grid(); const auto f = explorer_.findFrontiers(p, *g, tagPoints());
            if (f.empty()) {
                if (++empty < 3) { freshMap(); continue; }
                if (explorer_.blacklistSize() && !second) { second = true; empty = 0; say("trying the %zu failed frontiers once more", explorer_.blacklistSize()); explorer_.clearBlacklist(); continue; }
                say("exploration complete"); return;
            }
            empty = 0; const auto& b = f.front();
            say("frontier %d cells at (%.2f, %.2f), driving %.2f m to (%.2f, %.2f), %zu left", b.cells, b.centre.x, b.centre.y, b.path, b.goal.x, b.goal.y, f.size());
            const Nav r = drive(b.goal, false, std::min(goal_timeout_, 10 + b.path / 0.08), [&]() {
                Pose2D q; if (!pose(q)) return false;
                return timeLeft(q) < 0 || !FrontierExplorer::isNear(explorer_.findFrontiers(q, *grid(), tagPoints()), b.centre.x, b.centre.y, 0.35);
            });
            if (r == Nav::INTERRUPTED) { fails = 0; continue; }          // seen already: no need to drive all the way
            if (r == Nav::REACHED) {
                fails = 0; freshMap();
                standing = std::hypot(b.centre.x - lx, b.centre.y - ly) < 0.2 ? standing + 1 : 0; lx = b.centre.x; ly = b.centre.y;
                if (standing >= 2) { say("frontier at (%.2f, %.2f) doesn't go away, skipping it", lx, ly); explorer_.blacklist(lx, ly); standing = 0; }
            } else { ++fails; explorer_.blacklist(b.centre.x, b.centre.y); }
        }
    }

    // The lidar map is complete but tags are missing: show the camera the walls it hasn't seen
    void searchTags(double until)
    {
        if (!needTags()) return;
        if (!waitForCamera(10)) { say("%d of %d tags, but no camera pictures arrive: can't search", tagCount(), expected_tags_); return; }
        std::map<int, int> tries; std::vector<Pose2D> bad;
        for (int k = 0; k < 60 && needTags(); ++k) {
            const Pose2D p = where();
            if (timeLeft(p) < 0 || elapsed() > until) { say("time is up: tag search stopped with %d of %d", tagCount(), expected_tags_); return; }
            // 1. A tag was glimpsed but not confirmed: go and stand in front of it
            std::vector<TagEstimate> cand; { std::lock_guard<std::mutex> l(m_); cand = tags_.candidates(); }
            const auto c = std::find_if(cand.begin(), cand.end(), [&](const auto& e) { return tries[e.id] < 2; });
            if (c != cand.end()) {
                const auto spots = viewSpots(*c, p, 0.45, 0.70); const size_t n = tries[c->id]++;
                if (n >= spots.size()) continue;
                say("tag %d seen %d times, taking a closer look", c->id, c->count);
                if (drive(spots[n], true, goal_timeout_) == Nav::REACHED) { rest(1.0); spin(0.35, true); rest(0.3); spin(-0.35, true); rest(0.5); }
                continue;
            }
            // 2. The spot that shows the most unseen wall per second
            const auto g = grid(); ReachMap r; if (!r.build(*g, p.x, p.y, explorer_.robot_clearance, tagPoints())) { say("robot is boxed in: tag search stopped"); return; }
            const int step = std::max(1, static_cast<int>(0.10 / g->getResolution())); double best = 0, bg = 0; Pose2D goal; float path = 0;
            for (int j = 0; j < r.height(); j += step) for (int i = 0; i < r.width(); i += step) {
                const float d = r.at(i, j); if (!std::isfinite(d)) continue;
                const double x = gridtools::worldX(*g, i), y = gridtools::worldY(*g, j);
                if (std::any_of(bad.begin(), bad.end(), [&](const Pose2D& b) { return std::hypot(b.x - x, b.y - y) < 0.25; })) continue;
                double gain; { std::lock_guard<std::mutex> l(m_); gain = cover_.gain(*g, x, y, cam_offset_); }
                const double rate = gain / (6.0 + d / drive_speed_);
                if (gain > search_gain_ && rate > best) { best = rate; bg = gain; goal.x = x; goal.y = y; path = d; }
            }
            if (best <= 0) {
                say("every reachable wall was seen: %d of %d tags", tagCount(), expected_tags_);
                if (second_look_ || mode_ != "map") return;
                second_look_ = true; say("time is left, so looking once more from closer");       // without all tags the run has failed anyway
                std::lock_guard<std::mutex> l(m_); cover_.forget(); cover_.range_max = 0.75; cover_.plan_range = 0.65; continue;
            }
            say("tags %d of %d: driving %.2f m to (%.2f, %.2f) to see %.1f m of wall", tagCount(), expected_tags_, path, goal.x, goal.y, bg);
            if (path > 0.08) {
                const Nav n = drive(goal, false, goal_timeout_, [&]() { return !needTags(); });
                if (n == Nav::INTERRUPTED) return;
                if (n != Nav::REACHED) { bad.push_back(goal); continue; }
            }
            sweep("searching");
        }
        say("tag search done: %d of %d tags", tagCount(), expected_tags_);
    }

    void goHome()
    {
        Pose2D home; home.x = home.y = home.theta = 0; int fails = 0, close = 0;
        while (true) {
            const Pose2D p = where();
            say("returning to the start, %.2f m away", std::hypot(p.x, p.y));
            const Nav r = drive(home, true, 20 + homeDistance(p) / 0.08);
            if (r != Nav::REACHED) { if (++fails >= 5) { say("could not return: %d tries", fails); cancel(); break; } rest(1.0); continue; }
            rest(1.5);
            home_err_ = where(); ++close; const double e = std::hypot(home_err_.x, home_err_.y), a = std::fabs(home_err_.theta) * 180 / M_PI;
            say("at the start: %.1f cm and %.1f deg off by SLAM (check %d)", 100 * e, a, close);
            home_ok_ = e <= home_xy_ && a <= home_deg_;
            if (home_ok_ || close >= 3) break;
        }
    }

    bool mapRun()
    {
        waitForStart(); t0_ = t(); limit_ = map_limit_; rest(start_delay_); waitForCamera(6);
        for (int k = 0; k < 3; ++k) {                                    // the search can open up new ground
            explore(); searchTags(1e9);
            Pose2D p = where(); const auto g = grid();
            if (timeLeft(p) < 0 || explorer_.findFrontiers(p, *g, tagPoints()).empty()) break;
        }
        goHome();
        for (int k = 0; k < 3 && !saved_ok_; ++k) {
            if (!save_map_->wait_for_service(std::chrono::seconds(3))) { say("/save_map isn't available (try %d)", k + 1); continue; }
            auto f = save_map_->async_send_request(std::make_shared<std_srvs::srv::Trigger::Request>());
            if (f.wait_for(std::chrono::seconds(10)) != std::future_status::ready) { say("/save_map doesn't answer (try %d)", k + 1); continue; }
            const auto r = f.get(); saved_ok_ = r->success; say("/save_map: %s", r->message.c_str());
        }
        return home_ok_ && saved_ok_ && !needTags();
    }

    // ================================================================ patrol run
    void visit(const TagEstimate& first)
    {
        TagEstimate e = first; const int id = e.id; std::vector<Pose2D> failed;
        for (int k = 0; k < 4; ++k) {
            const Pose2D p = where();
            if (timeLeft(p) < 0) { say("no time left for tag %d", id); missed_.push_back(id); return; }
            { std::lock_guard<std::mutex> l(m_); if (const auto n = tags_.estimate(id)) e = *n; }
            auto spots = viewSpots(e, p, visit_distance_, 0.42);
            spots.erase(std::remove_if(spots.begin(), spots.end(), [&](const Pose2D& s) { return std::any_of(failed.begin(), failed.end(), [&](const Pose2D& f) { return std::hypot(f.x - s.x, f.y - s.y) < 0.08; }); }), spots.end());
            if (spots.empty()) { say("tag %d: no %sreachable place in front of it", id, k ? "other " : ""); if (failed.empty() || k >= 3) break; failed.clear(); continue; }
            const auto& s = spots.front();
            say("tag %d: driving to (%.2f, %.2f), try %d", id, s.x, s.y, k + 1);
            if (drive(s, true, goal_timeout_) != Nav::REACHED) { failed.push_back(s); continue; }
            const bool camera = waitForCamera(3);       // asked here, not at the start: Level 3 can set off before the camera runs
            bool seen = false; for (double a = t(); camera && t() - a < 1.5 && !seen; rest(0.05)) seen = sees(id, 0.5);
            if (camera && !seen && k < 2) { say("tag %d isn't in view from here", id); failed.push_back(s); continue; }
            say("tag %d %s, turning %.0f deg", id, seen ? "in view" : "expected here but not seen", visit_turn_deg_);
            if (spin(visit_turn_deg_ * M_PI / 180)) { visited_.push_back(id); ++visits_; say("tag %d done", id); return; }
            failed.push_back(s);
        }
        say("GIVING UP on tag %d, going on", id); missed_.push_back(id);
    }

    bool patrolRun()
    {
        say("mode patrol, run_dir %s: waiting until localised", run_dir_.c_str());
        t0_ = t(); limit_ = patrol_limit_; Pose2D p; double a = t(); int spins = 0;
        while (slam() != "localized" || !pose(p) || !grid()) {
            if (t() - a > 8 && spins < 2 && (slam() == "searching" || slam() == "ambiguous")) { say("still %s, turning once", slam().c_str()); spin(2 * M_PI); ++spins; a = t(); }
            if (elapsed() > 90) throw Stop{"not localised after 90 s (SLAM: " + slam() + ")"};
            rest(0.1);
        }
        say("localised at (%.2f, %.2f) %.0f deg", p.x, p.y, p.theta * 180 / M_PI);
        { std::lock_guard<std::mutex> l(m_); if (!tags_.load(run_dir_ + "/tags.csv")) say("ERROR: can't read %s/tags.csv", run_dir_.c_str()); publishObstacles(tags_.confirmed()); }
        // Known tags first, in ID order. Search only if some are still missing, then go on from the first new one so that the order is right.
        auto tagList = [&]() { std::lock_guard<std::mutex> l(m_); return tags_.confirmed(); };
        auto visitFrom = [&](int id) {
            while (true) {                                               // the list may grow on the way
                const auto list = tagList(); const auto n = std::find_if(list.begin(), list.end(), [&](const auto& e) { return e.id >= id; });
                if (n == list.end()) return;
                id = n->id + 1; visit(*n);
            }
        };
        visitFrom(1);
        if (needTags()) { say("only %d of %d tags are known: searching for the rest", tagCount(), expected_tags_); searchTags(elapsed() + 90); }
        for (const auto& e : tagList())
            if (std::find(visited_.begin(), visited_.end(), e.id) == visited_.end() && std::find(missed_.begin(), missed_.end(), e.id) == missed_.end()) { visitFrom(e.id); break; }
        goHome();
        return home_ok_ && missed_.empty() && static_cast<int>(std::set<int>(visited_.begin(), visited_.end()).size()) >= expected_tags_;
    }

    void summary(bool ok)
    {
        std::string v, m; for (int i : visited_) v += " " + std::to_string(i);
        for (int i : missed_) m += " " + std::to_string(i);
        char b[500]; std::snprintf(b, sizeof b, "SUMMARY %s %s: %.1f s of %.0f s, goals %d (%d failed), sweeps %d, tags known %d of %d, visited [%s ], missed [%s ], end %.1f cm %.1f deg by SLAM%s%s",
            mode_.c_str(), ok ? "OK" : "INCOMPLETE", elapsed(), limit_, goals_, goal_fails_, sweeps_, tagCount(), expected_tags_, v.c_str(), m.c_str(), 100 * std::hypot(home_err_.x, home_err_.y),
            std::fabs(home_err_.theta) * 180 / M_PI, mode_ == "map" ? (saved_ok_ ? ", map saved" : ", MAP NOT SAVED") : "", lost_once_ ? ", pose was lost on the way" : "");
        RCLCPP_INFO(get_logger(), "%s", b);
        std::ofstream(run_dir_ + "/summary_" + mode_ + ".txt") << b << "\n";
    }
};

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<Event2Mission>();
    rclcpp::executors::SingleThreadedExecutor ex; ex.add_node(node);
    std::thread spinner([&ex]() { ex.spin(); });
    node->run();
    std::this_thread::sleep_for(std::chrono::milliseconds(300));         // let the last messages out
    rclcpp::shutdown(); spinner.join();
    return 0;
}
