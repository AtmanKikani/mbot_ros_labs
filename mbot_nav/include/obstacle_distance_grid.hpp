#pragma once

#include "nav_msgs/msg/occupancy_grid.hpp"
#include <cmath>
#include <vector>
#include <geometry_msgs/msg/pose.hpp>

struct GridCell {
    int x;
    int y;
    GridCell(int x_, int y_) : x(x_), y(y_) {}
};

// Distance from every map cell to the nearest obstacle, in metres (exact Euclidean, cell centre to cell centre).
// Obstacles are occupied cells (value >= kOccupied) and any discs added with setDiscs(). Outside the map counts as
// an obstacle: distance 0.
class ObstacleDistanceGrid
{
public:
    static constexpr int8_t kOccupied = 50;
    struct Disc { double x, y, r; };   // world frame, metres

    ObstacleDistanceGrid();
    void computeDistFromMap(const nav_msgs::msg::OccupancyGrid &map);
    // Extra round obstacles the lidar map can't show (AprilTag stands). Kept for every later map, until replaced.
    void setDiscs(const std::vector<Disc> &discs);

    float getDistance(int x, int y) const;
    int8_t getOccupancy(int x, int y) const;
    bool isCellInGrid(int x, int y) const;

    int getWidth() const { return width_; }
    int getHeight() const { return height_; }
    float getResolution() const { return resolution_; }
    geometry_msgs::msg::Pose getOrigin() const { return origin_; }

    // World <-> grid. Cell centres are at +0.5; floor, so points left of or below the map give negative cells.
    GridCell worldToCell(double x, double y) const
    {
        return {static_cast<int>(std::floor((x - origin_.position.x) / resolution_)),
                static_cast<int>(std::floor((y - origin_.position.y) / resolution_))};
    }
    double cellX(int x) const { return origin_.position.x + (x + 0.5) * resolution_; }
    double cellY(int y) const { return origin_.position.y + (y + 0.5) * resolution_; }

private:
    void computeDistances();
    void applyDiscs();

    int width_;
    int height_;
    float resolution_; // meters/cell
    std::vector<float> wall_distances_;  // from the map only
    std::vector<float> distances_;       // walls and discs
    std::vector<int8_t> occupancy_;
    std::vector<Disc> discs_;
    geometry_msgs::msg::Pose origin_;
};
