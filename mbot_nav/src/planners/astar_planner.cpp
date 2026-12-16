#include "planners/astar_planner.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <queue>

using geometry_msgs::msg::Pose2D;

void AStarPlanner::markKnown(const ObstacleDistanceGrid& g, const GridCell& start)
{
    const int W = g.getWidth(), H = g.getHeight(), r = static_cast<int>(escape_radius / g.getResolution());
    known_.assign(static_cast<size_t>(W) * H, 0);
    for (int y = 0; y < H; ++y)
        for (int x = 0; x < W; ++x) {
            const int8_t o = g.getOccupancy(x, y);
            uint8_t ok = o >= 0 && o < ObstacleDistanceGrid::kOccupied;
            if (o < 0) {
                const int dx = x - start.x, dy = y - start.y;
                if (dx * dx + dy * dy <= r * r) ok = 1;
                else {   // a speck no ray happened to cross: most of its neighbours are free
                    int n = 0;
                    for (int j = -1; j <= 1; ++j)
                        for (int i = -1; i <= 1; ++i) { const int8_t q = g.getOccupancy(x + i, y + j); n += q >= 0 && q < ObstacleDistanceGrid::kOccupied; }
                    ok = n >= 5;
                }
            }
            known_[y * W + x] = ok;
        }
}

bool AStarPlanner::isLineFree(const ObstacleDistanceGrid& g, double x0, double y0, double x1, double y1, double min_distance) const
{
    const double len = std::hypot(x1 - x0, y1 - y0);
    const int n = std::max(1, static_cast<int>(std::ceil(len / (0.5 * g.getResolution()))));
    const bool have_known = known_.size() == static_cast<size_t>(g.getWidth()) * g.getHeight();
    for (int i = 0; i <= n; ++i) {
        const double u = static_cast<double>(i) / n;
        const GridCell c = g.worldToCell(x0 + u * (x1 - x0), y0 + u * (y1 - y0));
        if (!g.isCellInGrid(c.x, c.y) || g.getDistance(c.x, c.y) < min_distance) return false;
        if (have_known && !known_[c.y * g.getWidth() + c.x]) return false;
    }
    return true;
}

bool AStarPlanner::planPath(const ObstacleDistanceGrid& g, const Pose2D& start, const Pose2D& goal,
                            mbot_interfaces::msg::Pose2DArray& path)
{
    path.poses.clear();
    goal_error_ = path_length_ = 0.0;
    const int W = g.getWidth(), H = g.getHeight();
    const double res = g.getResolution();
    const GridCell s = g.worldToCell(start.x, start.y), t = g.worldToCell(goal.x, goal.y);
    if (W == 0 || !g.isCellInGrid(s.x, s.y)) return false;

    markKnown(g, s);
    const size_t N = static_cast<size_t>(W) * H;
    cost_.assign(N, std::numeric_limits<float>::infinity());
    parent_.assign(N, -1);
    closed_.assign(N, 0);

    const double esc = escape_radius / res, esc2 = esc * esc;
    const float hard = clearance, band = std::max(1e-3, clearance_soft - clearance);
    // May the robot's centre step from a cell at distance d0 to cell (x, y)?
    auto open_to = [&](int x, int y, float d0) {
        if (!g.isCellInGrid(x, y) || !known_[y * W + x]) return false;
        const float d = g.getDistance(x, y);
        if (d >= hard) return true;
        const int dx = x - s.x, dy = y - s.y;
        return dx * dx + dy * dy <= esc2 && d >= d0 - 1e-4f;    // leaving the inflation: never towards the wall
    };
    auto to_goal = [&](int x, int y) {                          // octile distance, never more than the real cost
        const float a = std::abs(x - t.x), b = std::abs(y - t.y);
        return std::max(a, b) + 0.41421356f * std::min(a, b);
    };

    struct Item { float f; int32_t i; bool operator>(const Item& o) const { return f > o.f; } };
    std::priority_queue<Item, std::vector<Item>, std::greater<>> open;
    const int si = s.y * W + s.x;
    cost_[si] = 0.0f; parent_[si] = si; open.push({to_goal(s.x, s.y), si});

    int best = si; double best_d = std::numeric_limits<double>::max();   // nearest reached cell to the goal
    static const int DX[8] = {1, -1, 0, 0, 1, 1, -1, -1}, DY[8] = {0, 0, 1, -1, 1, -1, 1, -1};
    while (!open.empty()) {
        const int32_t i = open.top().i;
        open.pop();
        if (closed_[i]) continue;
        closed_[i] = 1;
        const int x = i % W, y = i / W;
        const double d = std::hypot(g.cellX(x) - goal.x, g.cellY(y) - goal.y);
        if (d < best_d) { best_d = d; best = i; }
        if (x == t.x && y == t.y) break;
        const float di = g.getDistance(x, y);
        for (int k = 0; k < 8; ++k) {
            const int nx = x + DX[k], ny = y + DY[k];
            if (!open_to(nx, ny, di)) continue;
            if (k >= 4 && (!open_to(nx, y, di) || !open_to(x, ny, di))) continue;        // no corner cutting
            const int ni = ny * W + nx;
            if (closed_[ni]) continue;
            const float q = std::clamp((static_cast<float>(clearance_soft) - g.getDistance(nx, ny)) / band, 0.0f, 2.0f);
            const float c = cost_[i] + (k < 4 ? 1.0f : 1.41421356f) * (1.0f + static_cast<float>(clearance_weight) * q * q);
            if (c < cost_[ni]) { cost_[ni] = c; parent_[ni] = i; open.push({c + to_goal(nx, ny), ni}); }
        }
    }

    const bool exact = best == t.y * W + t.x;
    if (!exact && best_d > goal_snap) return false;
    goal_error_ = exact ? 0.0 : best_d;

    std::vector<int32_t> cells;
    for (int32_t i = best;; i = parent_[i]) { cells.push_back(i); if (parent_[i] == i) break; }
    std::reverse(cells.begin(), cells.end());

    // Points of the path: the robot itself, the cell centres, and the exact goal instead of the last centre.
    struct P { double x, y, d; };
    std::vector<P> p;
    for (int32_t i : cells) p.push_back({g.cellX(i % W), g.cellY(i / W), g.getDistance(i % W, i / W)});
    p.front().x = start.x; p.front().y = start.y;
    if (exact) {
        if (p.size() == 1) p.push_back(p.front());
        p.back().x = goal.x; p.back().y = goal.y;
    }

    // Keep only the corners: skip points while the straight line stays as far from the walls as the path it replaces
    // (up to the soft clearance, less one cell), so pruning can't pull the path out of the middle of a corridor.
    std::vector<size_t> keep;
    for (size_t a = 0; a + 1 < p.size();) {
        size_t b = a + 1;
        double dmin = std::min(p[a].d, p[a + 1].d);
        for (size_t c = a + 2; c < p.size(); ++c) {
            dmin = std::min(dmin, p[c].d);
            if (!isLineFree(g, p[a].x, p[a].y, p[c].x, p[c].y, std::min(dmin, clearance_soft) - res)) break;
            b = c;
        }
        // ... but never below the hard clearance where the path itself kept it
        while (b > a + 1) {
            double m = clearance_soft;
            for (size_t c = a; c <= b; ++c) m = std::min(m, p[c].d);
            if (isLineFree(g, p[a].x, p[a].y, p[b].x, p[b].y, std::min(m, clearance))) break;
            --b;
        }
        keep.push_back(b);
        a = b;
    }

    double px = start.x, py = start.y, th = start.theta;
    for (size_t k : keep) {
        Pose2D w; w.x = p[k].x; w.y = p[k].y; w.theta = 0.0;
        path_length_ += std::hypot(w.x - px, w.y - py);
        px = w.x; py = w.y;
        path.poses.push_back(w);
    }
    if (path.poses.empty()) { Pose2D w; w.x = p.back().x; w.y = p.back().y; path.poses.push_back(w); }
    // Heading at each waypoint: along the segment that arrives there. The caller sets the final heading if it matters.
    px = start.x; py = start.y;
    for (auto& w : path.poses) {
        if (std::hypot(w.x - px, w.y - py) > 0.5 * res) th = std::atan2(w.y - py, w.x - px);
        w.theta = th; px = w.x; py = w.y;
    }
    return true;
}
