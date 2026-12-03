#include "planners/astar_planner.hpp"

#include <cmath>
#include <limits>

float AStarPlanner::heuristic(int x1, int y1, int x2, int y2) {
    return std::hypot(x2 - x1, y2 - y1);
}

bool AStarPlanner::isLineFree(const ObstacleDistanceGrid& dist_grid, float x0, float y0, float x1, float y1)
{
    const float step = dist_grid.getResolution() * 0.5f;
    const float dx = x1 - x0;
    const float dy = y1 - y0;
    const float dist = std::hypot(dx, dy);
    const float angle = std::atan2(dy, dx);

    for (float d = 0.0f; d <= dist; d += step) {
        float x = x0 + std::cos(angle) * d;
        float y = y0 + std::sin(angle) * d;
        int grid_x = static_cast<int>((x - dist_grid.getOrigin().position.x) / dist_grid.getResolution());
        int grid_y = static_cast<int>((y - dist_grid.getOrigin().position.y) / dist_grid.getResolution());
        if (!dist_grid.isCellInGrid(grid_x, grid_y) || dist_grid.getDistance(grid_x, grid_y) < 0.15f) {
            return false;
        }
    }
    return true;
}

std::vector<std::pair<int, int>> AStarPlanner::backtraceWaypoints(
    const std::unordered_map<int, int>& came_from, int goal_idx, int width) 
{
    std::vector<std::pair<int, int>> path;
    int current = goal_idx;

    while (true) {
        path.emplace_back(current % width, current / width);
        int next = came_from.at(current);
        if (next == current) break; // We found the start node!
        current = next;
    }

    std::reverse(path.begin(), path.end());
    return path;
}

bool AStarPlanner::planPath(const ObstacleDistanceGrid& dist_grid,
                            const geometry_msgs::msg::Pose2D& start,
                            const geometry_msgs::msg::Pose2D& goal,
                            mbot_interfaces::msg::Pose2DArray& path) {
    path.poses.clear();

    mbot_interfaces::msg::Pose2DArray raw_path;
    
    const float res = dist_grid.getResolution();
    const float origin_x  = dist_grid.getOrigin().position.x;
    const float origin_y  = dist_grid.getOrigin().position.y;
    const int width = dist_grid.getWidth();

    // start and goal in grid coordinates
    int start_x = static_cast<int>((start.x - origin_x) / res);
    int start_y = static_cast<int>((start.y - origin_y) / res);
    int goal_x = static_cast<int>((goal.x - origin_x) / res);
    int goal_y = static_cast<int>((goal.y - origin_y) / res);

    // Min-priority queue
    std::priority_queue<AStarNode, std::vector<AStarNode>, std::greater<>> open;
    // Hash tables, similar to python's dict
    std::unordered_map<int, float> cost_so_far;
    std::unordered_map<int, int> came_from;

    int start_idx = toIndex(start_x, start_y, width);
    int goal_idx = toIndex(goal_x, goal_y, width);

    open.push({start_x, start_y, 0.0f, heuristic(start_x, start_y, goal_x, goal_y)});
    cost_so_far[start_idx] = 0.0f;
    came_from[start_idx] = start_idx;

    struct Offset { int x; int y; };
    const std::vector<Offset> connected_neighbors = {
        {1, 0}, {-1, 0}, {0, 1}, {0, -1},  // Cardinal directions
        {1, 1}, {1, -1}, {-1, 1}, {-1, -1} // Diagonals
    };

    while (!open.empty()) {
        AStarNode current = open.top();
        open.pop();

        int curr_idx = toIndex(current.x, current.y, width);
        if (curr_idx == goal_idx) {
            // goal reached, generate the path
            auto waypoints_idx = backtraceWaypoints(came_from, goal_idx, width);
            // UPDATED,DEC.1
            for (size_t i = 0; i < waypoints_idx.size(); ++i) {
                const auto& [x, y] = waypoints_idx[i];
                // generate world frame pose
                geometry_msgs::msg::Pose2D pose;
                pose.x = x * res + origin_x;
                pose.y = y * res + origin_y;
                if (i + 1 < waypoints_idx.size()) {
                    // heading: point toward the next waypoint
                    const auto& [next_x, next_y] = waypoints_idx[i + 1];
                    pose.theta = std::atan2(next_y - y, next_x - x);
                } else {
                    // last waypoint: use the goal heading
                    pose.theta = goal.theta;
                }
                raw_path.poses.push_back(pose);
            }
            path = smoothPath(dist_grid, raw_path);
            return true;
        }

        for (const auto& offset : connected_neighbors) {
            int nx = current.x + offset.x;
            int ny = current.y + offset.y;

            // 1. inside the map?
            if (!dist_grid.isCellInGrid(nx, ny)) continue;

            // 2. can we drive here? (wall, unknown, or too close to a wall)
            int8_t occ = dist_grid.getOccupancy(nx, ny);
            if (occ >= 50 || occ < 0) continue;
            if (dist_grid.getDistance(nx, ny) < inflation_radius_) continue;

            // 3. cost of the move: straight = 1 cell, diagonal = sqrt(2) cells
            bool diagonal = (offset.x != 0 && offset.y != 0);
            float step_cost = diagonal ? std::sqrt(2.0f) : 1.0f;
            float new_cost = cost_so_far[curr_idx] + step_cost;

            // 4. update only if this cell is new, or we found a cheaper way
            int n_idx = toIndex(nx, ny, width);
            auto it = cost_so_far.find(n_idx);
            if (it == cost_so_far.end() || new_cost < it->second) {
                cost_so_far[n_idx] = new_cost;
                came_from[n_idx] = curr_idx;
                float priority = new_cost + heuristic(nx, ny, goal_x, goal_y);
                open.push({nx, ny, new_cost, priority});
            }
            (void)nx; (void)ny;
        }
    }

    return false;
}

mbot_interfaces::msg::Pose2DArray AStarPlanner::smoothPath(
    const ObstacleDistanceGrid& dist_grid, const mbot_interfaces::msg::Pose2DArray& raw_path)
{
    mbot_interfaces::msg::Pose2DArray pruned;
    if (raw_path.poses.empty()) return pruned;

    const auto& pts = raw_path.poses;
    const size_t last = pts.size() - 1;

    // always keep the start
    pruned.poses.push_back(pts[0]);

    size_t i = 0;
    while (i < last) {
        // try the farthest point first, then move closer
        size_t j = last;
        while (j > i + 1 && !isLineFree(dist_grid, pts[i].x, pts[i].y, pts[j].x, pts[j].y)) {
            --j;
        }
        // keep pts[j]; if j == i + 1 we keep it even when isLineFree fails,
        // so i always moves forward and the loop cannot get stuck
        pruned.poses.push_back(pts[j]);
        i = j;
    }

    (void)dist_grid;
    return pruned;
}
