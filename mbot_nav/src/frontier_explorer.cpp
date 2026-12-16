#include "frontier_explorer.hpp"
#include <algorithm>
#include <limits>
#include <queue>

using namespace gridtools;

std::optional<geometry_msgs::msg::Pose2D> FrontierExplorer::selectGoal(const geometry_msgs::msg::Pose2D& robot_pose,
                                                                       const ObstacleDistanceGrid& dist_grid)
{
    const auto f = findFrontiers(robot_pose, dist_grid);
    if (f.empty()) return std::nullopt;
    return f.front().goal;
}

bool FrontierExplorer::isNear(const std::vector<Frontier>& f, double x, double y, double r)
{
    return std::any_of(f.begin(), f.end(), [&](const Frontier& a) { return std::hypot(a.centre.x - x, a.centre.y - y) < r; });
}

// Free cell (0-49: our map never holds an exact 0) that touches unknown space
bool FrontierExplorer::isFrontierCell(int x, int y, const ObstacleDistanceGrid& g)
{
    if (!isFree(g, x, y)) return false;
    for (int dy = -1; dy <= 1; ++dy)
        for (int dx = -1; dx <= 1; ++dx)
            if ((dx || dy) && g.isCellInGrid(x + dx, y + dy) && g.getOccupancy(x + dx, y + dy) < 0) return true;
    return false;
}

std::vector<std::vector<int>> FrontierExplorer::clusterFrontiers(const std::vector<int>& cells, const ObstacleDistanceGrid& g) const
{
    const int w = g.getWidth(), r = std::max(1, static_cast<int>(std::lround(max_cluster_link_distance / g.getResolution())));
    std::vector<char> open(static_cast<size_t>(w) * g.getHeight(), 0);
    for (int c : cells) open[c] = 1;
    std::vector<std::vector<int>> out;
    for (int c : cells) {
        if (!open[c]) continue;
        std::vector<int> group{c}; open[c] = 0;
        for (size_t k = 0; k < group.size(); ++k) {
            const int x = group[k] % w, y = group[k] / w;
            for (int dy = -r; dy <= r; ++dy) for (int dx = -r; dx <= r; ++dx) {
                if (!g.isCellInGrid(x + dx, y + dy)) continue;
                const int n = (y + dy) * w + x + dx;
                if (open[n]) { open[n] = 0; group.push_back(n); }
            }
        }
        out.push_back(std::move(group));
    }
    return out;
}

std::vector<FrontierExplorer::Frontier> FrontierExplorer::findFrontiers(const geometry_msgs::msg::Pose2D& robot, const ObstacleDistanceGrid& g,
                                                                        const std::vector<std::pair<double, double>>& extra)
{
    std::vector<Frontier> out;
    const int w = g.getWidth(), h = g.getHeight(); const double res = g.getResolution();
    if (w <= 0 || h <= 0) return out;
    ReachMap reach;
    if (!reach.build(g, robot.x, robot.y, robot_clearance, extra)) return out;

    // 1. From the cells the robot can reach, spread on through free cells that are only passage_clearance from walls,
    //    at most view_distance further. Frontier cells found there have an opening wide enough to matter.
    std::vector<float> over(static_cast<size_t>(w) * h, ReachMap::kInf);
    using Q = std::pair<float, int>; std::priority_queue<Q, std::vector<Q>, std::greater<>> q;
    for (int j = 0; j < h; ++j) for (int i = 0; i < w; ++i)
        if (std::isfinite(reach.at(i, j))) { over[j * w + i] = 0.0f; q.emplace(0.0f, j * w + i); }
    std::vector<int> cells;
    while (!q.empty()) {
        const auto [c, k] = q.top(); q.pop();
        if (c > over[k]) continue;
        const int i = k % w, j = k / w;
        if (isFrontierCell(i, j, g)) cells.push_back(k);
        for (int dj = -1; dj <= 1; ++dj) for (int di = -1; di <= 1; ++di) {
            const int a = i + di, b = j + dj;
            if ((!di && !dj) || !isFree(g, a, b) || g.getDistance(a, b) < passage_clearance) continue;
            const float n = c + static_cast<float>(res) * ((di && dj) ? 1.41421356f : 1.0f);
            if (n <= view_distance && n < over[b * w + a]) { over[b * w + a] = n; q.emplace(n, b * w + a); }
        }
    }

    // 2. One goal per cluster: the closest place to drive to from which the frontier is within view_distance
    for (const auto& group : clusterFrontiers(cells, g)) {
        if (static_cast<int>(group.size()) < min_cluster_cells) continue;
        double mx = 0, my = 0;
        for (int c : group) { mx += c % w; my += c / w; }
        mx /= group.size(); my /= group.size();
        const int m = *std::min_element(group.begin(), group.end(), [&](int a, int b) {
            return std::hypot(a % w - mx, a / w - my) < std::hypot(b % w - mx, b / w - my); });
        Frontier f; f.cells = static_cast<int>(group.size());
        f.centre.x = worldX(g, m % w); f.centre.y = worldY(g, m / w);
        if (std::any_of(blacklist_.begin(), blacklist_.end(), [&](const auto& b) { return std::hypot(b.first - f.centre.x, b.second - f.centre.y) < blacklist_radius; })) continue;

        // Candidates in view; if the robot already stands in view of it, the one closest to the frontier instead
        const int r = static_cast<int>(std::ceil((view_distance + 0.2) / res)); double best = 1e9, best_close = 1e9; int gx = -1, gy = -1, cx = -1, cy = -1;
        for (int j = m / w - r; j <= m / w + r; ++j) for (int i = m % w - r; i <= m % w + r; ++i) {
            const double p = reach.at(i, j);
            if (!std::isfinite(p) || p < min_frontier_distance) continue;
            const double e = res * std::hypot(i - m % w, j - m / w);
            if (e > view_distance + 0.2 || !lineOfSight(g, worldX(g, i), worldY(g, j), f.centre.x, f.centre.y)) continue;
            if (e <= view_distance && p < best) { best = p; gx = i; gy = j; }
            if (e < best_close) { best_close = e; cx = i; cy = j; }
        }
        const double here = std::hypot(robot.x - f.centre.x, robot.y - f.centre.y);
        if (gx < 0 || here < view_distance) { gx = cx; gy = cy; }
        if (gx < 0) continue;
        f.goal.x = worldX(g, gx); f.goal.y = worldY(g, gy); f.path = reach.at(gx, gy);
        f.goal.theta = std::atan2(f.centre.y - f.goal.y, f.centre.x - f.goal.x);
        f.cost = f.path - size_bonus * std::min(1.0, f.cells * res);
        out.push_back(f);
    }
    std::sort(out.begin(), out.end(), [](const Frontier& a, const Frontier& b) { return a.cost < b.cost; });
    return out;
}
