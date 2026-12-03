#include "obstacle_distance_grid.hpp"
#include <limits>
#include <cmath>

ObstacleDistanceGrid::ObstacleDistanceGrid()
: width_(0), height_(0), resolution_(0.05f)
{}

void ObstacleDistanceGrid::computeDistFromMap(const nav_msgs::msg::OccupancyGrid &map)
{
    width_ = map.info.width;
    height_ = map.info.height;
    resolution_ = map.info.resolution;
    origin_ = map.info.origin;

    occupancy_ = map.data;
    distances_.assign(width_ * height_, std::numeric_limits<float>::max());

    computeDistances();
}

bool ObstacleDistanceGrid::isCellInGrid(int x, int y) const
{
    return (x >= 0 && x < width_ && y >= 0 && y < height_);
}

float ObstacleDistanceGrid::getDistance(int x, int y) const
{
    if (!isCellInGrid(x, y)) return std::numeric_limits<float>::max();
    return distances_[y * width_ + x];
}

int8_t ObstacleDistanceGrid::getOccupancy(int x, int y) const
{
    if (!isCellInGrid(x, y)) return -1;  // unknown if out of bounds
    return occupancy_[y * width_ + x];
}

void ObstacleDistanceGrid::computeDistances()
{
    std::queue<GridCell> queue;

    // Step 1: Initialize queue with all occupied cells (value >= 50)
    for (int y = 0; y < height_; ++y) {
        for (int x = 0; x < width_; ++x) {
            int idx = y * width_ + x;
            if (occupancy_[idx] >= 50) {
                distances_[idx] = 0.0f;
                queue.emplace(x, y);
            }
        }
    }
    // UPDATED,DEC.1
    // 8-connected neighbors (same style as astar_planner.cpp)
    struct Offset { int x; int y; };
    const std::vector<Offset> neighbors = {
        {1, 0}, {-1, 0}, {0, 1}, {0, -1},   // straight
        {1, 1}, {1, -1}, {-1, 1}, {-1, -1}  // diagonal
    };
    const float diag_step = resolution_ * std::sqrt(2.0f);

    // Step 2: BFS outward from the walls
    while (!queue.empty()) {
        GridCell cell = queue.front();
        queue.pop();
        float cell_dist = distances_[cell.y * width_ + cell.x];

        for (const auto& offset : neighbors) {
            int nx = cell.x + offset.x;
            int ny = cell.y + offset.y;
            if (!isCellInGrid(nx, ny)) continue;

            bool diagonal = (offset.x != 0 && offset.y != 0);
            float new_dist = cell_dist + (diagonal ? diag_step : resolution_);

            // only update when the new distance is smaller
            int n_idx = ny * width_ + nx;
            if (new_dist < distances_[n_idx]) {
                distances_[n_idx] = new_dist;
                queue.emplace(nx, ny);
            }
        }
    }
}