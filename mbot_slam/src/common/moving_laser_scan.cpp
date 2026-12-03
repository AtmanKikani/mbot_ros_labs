#include "common/moving_laser_scan.hpp"
#include "common/utils.hpp"
#include <cmath>

// Linear interpolation for geometry_msgs::msg::Point
inline geometry_msgs::msg::Point linearInterpolatePoint(const geometry_msgs::msg::Point& a,
                                           const geometry_msgs::msg::Point& b,
                                           float t)
{
    geometry_msgs::msg::Point out;
    out.x = a.x + t * (b.x - a.x);
    out.y = a.y + t * (b.y - a.y);
    out.z = a.z + t * (b.z - a.z);
    return out;
}


MovingLaserScan::MovingLaserScan(const sensor_msgs::msg::LaserScan& scan,
                                 const Pose& start_pose,
                                 const Pose& end_pose)
{
    deskewScan(scan, start_pose, end_pose);
}

void MovingLaserScan::deskewScan(const sensor_msgs::msg::LaserScan& scan,
                                 const Pose& start_pose,
                                 const Pose& end_pose)
{
    const size_t num_rays = scan.ranges.size();
    rays_.clear();
    rays_.reserve(num_rays);

    // Poses are lidar_link in odom, so yaw already includes the lidar's +pi mount;
    // beam angles (measured in lidar_link) can be added to it directly.
    const double yaw_start = yawFromQuaternion(start_pose.orientation);
    const double delta_yaw = angleDiff(yawFromQuaternion(end_pose.orientation), yaw_start);

    // Ray timing. The RPLidar spins clockwise, and sllidar_ros2 (inverted:=false) writes the
    // samples reversed: ranges[N-1-k] = k-th sample measured (sllidar_node.cpp publish_scan).
    // So the LAST array element is measured first (t=0, start_pose) and ranges[0] last (t=1,
    // end_pose), even though time_increment is published positive. Verified on the slam_test
    // bag (scripts/deskew_timing_sweep.py): forward order is worse than no deskew at all.
    const double t_step = (num_rays > 1) ? 1.0 / static_cast<double>(num_rays - 1) : 0.0;

    for (size_t i = 0; i < num_rays; ++i)
    {
        const float range = scan.ranges[i];
        if (!std::isfinite(range) || range < scan.range_min || range > scan.range_max) {
            continue;  // index i still drives t below, so skipping keeps timing correct
        }

        const double t          = (num_rays - 1 - i) * t_step;  // reversed: see above
        const double beam_angle = scan.angle_min + i * scan.angle_increment;  // lidar frame

        InterpolatedRay ray;
        ray.origin = linearInterpolatePoint(start_pose.position, end_pose.position, t);
        ray.theta  = wrapToPi(yaw_start + t * delta_yaw + beam_angle);       // odom frame
        ray.range  = range;  // a length measured from the sensor: deskew moves its origin, not its length
        rays_.push_back(ray);
    }
}
