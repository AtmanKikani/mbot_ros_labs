#pragma once

#include <array>
#include <string>
#include <vector>
#include "common/mapping.hpp"

// SLAM and localisation by scan-to-map matching (2026-12-16). No ROS in here, so slam_node and the offline
// slam_replay run exactly the same code.
//
// Every scan: predict the pose with odometry, then shift and turn the scan until its points lie on the walls already
// in the map (point-to-line Gauss-Newton, with odometry as a weak prior). The map is a 2 cm grid whose cells keep the
// mean of the wall points seen there, so walls are known to about a millimetre although the cells are 2 cm.
// Why not the particle filter: on the same recordings it ended 4 cm off (worst 45 cm), this well under 1 cm.
struct Pose2 { double x{0}, y{0}, th{0}; };
struct Pt2 { double x, y; };

Pose2 compose(const Pose2& a, const Pose2& b);      // a * b
Pose2 between(const Pose2& a, const Pose2& b);      // a^-1 * b

class PointMap {
public:
    PointMap(double size_m, double res);
    void clear();
    void add(const std::vector<Pt2>& world_points);
    // Index of the nearest cell within gate that holds at least min_count points, or -1
    int nearest(double x, double y, double gate, int min_count) const;
    bool save(const std::string& file) const;
    bool load(const std::string& file);
    // Distance to the nearest wall point, capped at cap (m), for the global search
    std::vector<float> distanceField(double cap, int min_count) const;

    double res; int W;
    std::vector<float> n, sx, sy, nx, ny, flat;     // count, sums, wall normal, how line-like the surroundings are
    int ix(double v) const;
private:
    void updateNormal(int c);
};

class ScanSlam {
public:
    explicit ScanSlam(double grid_size_m = 10.0, double grid_res = 0.02);

    struct Track { bool ok{false}; int inliers{0}; double inlier_fraction{0}, residual{0}; };
    struct Located { bool ok{false}; Pose2 pose; double cost{0}, margin{0}, inlier_fraction{0}; };

    // ranges as published (newest ray first, lidar turned by pi) -> points in the robot frame at the scan's centre.
    // a, c, b: odometry at the scan's start, centre and end.
    static std::vector<Pt2> deskew(const float* ranges, size_t count, const Pose2& a, const Pose2& c, const Pose2& b);

    Track process(const std::vector<Pt2>& scan, const Pose2& odom);   // odom at the scan's centre
    Located locate(const std::vector<Pt2>& scan) const;               // search the whole map, no prior
    void setPose(const Pose2& pose, const Pose2& odom);               // after locate()
    void setLocalizing(bool on) { localizing_ = on; }                 // true: never change the map

    const Pose2& pose() const { return x_; }
    bool started() const { return started_; }
    int keyframes() const { return keyframes_; }
    const OccupancyGrid& grid() const { return grid_; }
    std::vector<int8_t> picture() const;            // the grid, or with clean_map or clean_copy only its confirmed walls

    bool save(const std::string& dir) const;        // map.pgm, map.yaml, points.bin
    bool load(const std::string& dir);

    double max_range = 4.0, odom_sigma_scale = 3.0;
    bool clean_map = false;                         // map.pgm and /map are the picture (Event 1: nothing drives by the map)
    bool clean_copy = false;                        // the picture goes to map_clean.pgm and /map_clean; navigation keeps the full grid (Event 2)

private:
    bool align(const std::vector<Pt2>& p, Pose2& x, const double* sigma, const std::array<double, 2>& gates,
               int iterations, int min_count, Track& out) const;
    void insert(const std::vector<Pt2>& scan);

    PointMap map_; OccupancyGrid grid_; std::vector<uint16_t> hits_, passes_;     // scans that hit / crossed each cell, for picture()
    Pose2 x_, odom_, key_; bool started_{false}, localizing_{false}; int keyframes_{0}, still_{0};
};
