#pragma once

#include "obstacle_distance_grid.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <queue>
#include <utility>
#include <vector>

// Small helpers on the map shared by the explorer and the Event 2 mission: cell <-> world, line of sight, and the
// driving distance from the robot to every cell it can reach.
namespace gridtools {

constexpr int kOccupied = 50;

inline bool isFree(const ObstacleDistanceGrid& g, int x, int y)
{
    const int o = g.getOccupancy(x, y);       // -1 outside the grid
    return o >= 0 && o < kOccupied;
}
inline int cellX(const ObstacleDistanceGrid& g, double x) { return static_cast<int>(std::floor((x - g.getOrigin().position.x) / g.getResolution())); }
inline int cellY(const ObstacleDistanceGrid& g, double y) { return static_cast<int>(std::floor((y - g.getOrigin().position.y) / g.getResolution())); }
inline double worldX(const ObstacleDistanceGrid& g, int i) { return g.getOrigin().position.x + (i + 0.5) * g.getResolution(); }
inline double worldY(const ObstacleDistanceGrid& g, int j) { return g.getOrigin().position.y + (j + 0.5) * g.getResolution(); }

// True if no wall lies between a and b. The last end_slack metres are ignored: a tag hangs on a wall, and its
// measured position may be a little inside it.
inline bool lineOfSight(const ObstacleDistanceGrid& g, double ax, double ay, double bx, double by, double end_slack = 0.0)
{
    const double L = std::hypot(bx - ax, by - ay), step = 0.5 * g.getResolution();
    for (double s = 0.0; s < L - end_slack; s += step) {
        const double f = s / L;
        if (g.getOccupancy(cellX(g, ax + f * (bx - ax)), cellY(g, ay + f * (by - ay))) >= kOccupied) return false;
    }
    return true;
}

}  // namespace gridtools

// Dijkstra over free cells whose distance to the nearest wall is at least `clearance`.
class ReachMap
{
public:
    static constexpr float kInf = std::numeric_limits<float>::infinity();
    // Obstacles the lidar can't see (standing tags), as centre points with this radius.
    static constexpr double kTagRadius = 0.06;

    bool build(const ObstacleDistanceGrid& g, double x, double y, double clearance,
               const std::vector<std::pair<double, double>>& extra = {})
    {
        using namespace gridtools;
        w_ = g.getWidth(); h_ = g.getHeight();
        d_.assign(static_cast<size_t>(w_) * h_, kInf);
        const double res = g.getResolution();
        std::vector<char> blocked(d_.size(), 0);
        for (const auto& [ex, ey] : extra) {
            const double R = kTagRadius + clearance; const int r = static_cast<int>(R / res) + 1, cx = cellX(g, ex), cy = cellY(g, ey);
            for (int j = std::max(0, cy - r); j <= std::min(h_ - 1, cy + r); ++j)
                for (int i = std::max(0, cx - r); i <= std::min(w_ - 1, cx + r); ++i)
                    if (std::hypot(worldX(g, i) - ex, worldY(g, j) - ey) < R) blocked[idx(i, j)] = 1;
        }
        auto ok = [&](int i, int j) { return isFree(g, i, j) && g.getDistance(i, j) >= clearance && !blocked[idx(i, j)]; };

        // The robot may stand closer to a wall than the clearance: start from the nearest good cell within 25 cm
        int sx = cellX(g, x), sy = cellY(g, y);
        if (!g.isCellInGrid(sx, sy) || !ok(sx, sy)) {
            const int r = static_cast<int>(0.25 / res); double best = 1e9; int bx = -1, by = -1;
            for (int j = std::max(0, sy - r); j <= std::min(h_ - 1, sy + r); ++j)
                for (int i = std::max(0, sx - r); i <= std::min(w_ - 1, sx + r); ++i) {
                    const double q = std::hypot(i - sx, j - sy);
                    if (q < best && q <= r && ok(i, j) && lineOfSight(g, x, y, worldX(g, i), worldY(g, j))) { best = q; bx = i; by = j; }
                }
            if (bx < 0) return false;
            sx = bx; sy = by;
        }
        using Q = std::pair<float, int>;
        std::priority_queue<Q, std::vector<Q>, std::greater<>> q;
        d_[idx(sx, sy)] = 0.0f; q.emplace(0.0f, idx(sx, sy));
        while (!q.empty()) {
            const auto [c, k] = q.top(); q.pop();
            if (c > d_[k]) continue;
            const int i = k % w_, j = k / w_;
            for (int dj = -1; dj <= 1; ++dj) for (int di = -1; di <= 1; ++di) {
                const int a = i + di, b = j + dj;
                if ((!di && !dj) || !g.isCellInGrid(a, b) || !ok(a, b)) continue;
                const float n = c + static_cast<float>(res) * ((di && dj) ? 1.41421356f : 1.0f);
                if (n < d_[idx(a, b)]) { d_[idx(a, b)] = n; q.emplace(n, idx(a, b)); }
            }
        }
        return true;
    }
    float at(int i, int j) const { return (i < 0 || j < 0 || i >= w_ || j >= h_) ? kInf : d_[idx(i, j)]; }
    float at(const ObstacleDistanceGrid& g, double x, double y) const { return at(gridtools::cellX(g, x), gridtools::cellY(g, y)); }
    // Driving distance to the closest reachable cell within r of (x, y)
    float near(const ObstacleDistanceGrid& g, double x, double y, double r) const
    {
        const int c = gridtools::cellX(g, x), e = gridtools::cellY(g, y), n = static_cast<int>(r / g.getResolution()); float b = kInf;
        for (int j = -n; j <= n; ++j) for (int i = -n; i <= n; ++i) if (i * i + j * j <= n * n) b = std::min(b, at(c + i, e + j));
        return b;
    }
    int width() const { return w_; }
    int height() const { return h_; }

private:
    size_t idx(int i, int j) const { return static_cast<size_t>(j) * w_ + i; }
    int w_{0}, h_{0};
    std::vector<float> d_;
};
