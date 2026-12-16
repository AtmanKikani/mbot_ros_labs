#pragma once

#include <cmath>
#include <optional>
#include <utility>
#include <vector>
#include <geometry_msgs/msg/point.hpp>
#include <geometry_msgs/msg/pose2_d.hpp>
#include "obstacle_distance_grid.hpp"
#include "reach_map.hpp"

// Nearest-frontier exploration. A frontier is the border between seen floor and unknown space. Only borders the robot
// could drive through count: rays that escape through a thin gap between two wall boards must not lure it outside.
class FrontierExplorer
{
public:
    struct Frontier {
        geometry_msgs::msg::Point centre;    // the frontier cell closest to the cluster's mean
        int cells{0};
        geometry_msgs::msg::Pose2D goal;     // where to drive to look at it, with clearance
        double path{0.0};                    // m, driving distance to the goal
        double cost{0.0};                    // path minus the size bonus
    };

    // Best frontier goal, or nothing when the reachable maze is mapped.
    std::optional<geometry_msgs::msg::Pose2D> selectGoal(const geometry_msgs::msg::Pose2D& robot_pose,
                                                         const ObstacleDistanceGrid& dist_grid);

    // All frontiers worth driving to, cheapest first. `extra` = obstacles the lidar can't see.
    std::vector<Frontier> findFrontiers(const geometry_msgs::msg::Pose2D& robot_pose, const ObstacleDistanceGrid& dist_grid,
                                        const std::vector<std::pair<double, double>>& extra = {});

    // Goals that failed: frontiers within blacklist_radius of these points are skipped.
    void blacklist(double x, double y) { blacklist_.emplace_back(x, y); }
    void clearBlacklist() { blacklist_.clear(); }
    size_t blacklistSize() const { return blacklist_.size(); }
    // True if a point lies within r of one of the frontiers
    static bool isNear(const std::vector<Frontier>& f, double x, double y, double r);

    double robot_clearance = 0.15;          // m: the robot turns within 0.125 m
    double passage_clearance = 0.06;        // m: frontier cells must be this far from walls, so gaps under 12 cm don't count
    double max_cluster_link_distance = 0.05;// m: frontier cells closer than this belong together
    int    min_cluster_cells = 10;          // a finished real maze leaves about 29 specks, all smaller
    double view_distance = 0.30;            // m: drive to within this distance of the frontier
    double min_frontier_distance = 0.10;    // m: don't send the robot to where it already stands
    double size_bonus = 0.3;                // m of driving that a 1 m wide frontier is worth
    double blacklist_radius = 0.25;         // m

private:
    static bool isFrontierCell(int x, int y, const ObstacleDistanceGrid& dist_grid);
    std::vector<std::vector<int>> clusterFrontiers(const std::vector<int>& cells, const ObstacleDistanceGrid& dist_grid) const;
    std::vector<std::pair<double, double>> blacklist_;
};
