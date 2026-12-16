#pragma once

#include "geometry_msgs/msg/pose2_d.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "mbot_interfaces/msg/pose2_d_array.hpp"
#include "obstacle_distance_grid.hpp"

#include <cstdint>
#include <vector>

// A* on the obstacle distance grid (8-connected).
//   - Hard clearance: the robot's centre never gets closer than `clearance` to a wall. Turning on the spot sweeps a
//     circle of 0.126 m radius, the safety layer keeps 1.2 cm, and the map is drawn in 2 cm cells: 0.16 m.
//   - Clearance cost: closer than `clearance_soft` a step costs up to (1 + clearance_weight) times its length, which
//     keeps the path in the middle of a corridor.
//   - Unknown cells are closed, except close to the robot (it stands there) and single specks between known cells.
//   - Start inside the inflation (the robot stopped near a wall): it may leave, but only moving away from the wall.
//   - Goal not reachable: plans to the nearest reachable cell, if that is within `goal_snap` of the goal.
class AStarPlanner {
public:
    AStarPlanner() = default;

    bool planPath(const ObstacleDistanceGrid& dist_grid,
                  const geometry_msgs::msg::Pose2D& start,
                  const geometry_msgs::msg::Pose2D& goal,
                  mbot_interfaces::msg::Pose2DArray& path);

    // True if the straight line keeps `min_distance` from walls and crosses no unknown area.
    bool isLineFree(const ObstacleDistanceGrid& dist_grid,
                    double x0, double y0, double x1, double y1, double min_distance) const;

    double goalError() const { return goal_error_; }   // m from the end of the last path to the requested goal
    double pathLength() const { return path_length_; }  // m, last path

    // ---- tunables (navigation_node exposes them) ----
    double clearance        = 0.16;   // m
    double clearance_soft   = 0.30;   // m
    double clearance_weight = 6.0;
    double escape_radius    = 0.25;   // m around the start where unknown cells and the inflation may be crossed
    double goal_snap        = 0.30;   // m

private:
    // Cells the robot's centre may cross as far as map knowledge goes (clearance is checked separately).
    void markKnown(const ObstacleDistanceGrid& dist_grid, const GridCell& start);

    std::vector<uint8_t> known_, closed_;
    std::vector<float> cost_;
    std::vector<int32_t> parent_;
    double goal_error_{0.0}, path_length_{0.0};
};
