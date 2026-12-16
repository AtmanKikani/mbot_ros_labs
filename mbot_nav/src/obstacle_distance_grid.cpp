#include "obstacle_distance_grid.hpp"
#include <algorithm>
#include <cmath>
#include <limits>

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
    computeDistances();
    applyDiscs();
}

void ObstacleDistanceGrid::setDiscs(const std::vector<Disc> &discs)
{
    discs_ = discs;
    applyDiscs();
}

bool ObstacleDistanceGrid::isCellInGrid(int x, int y) const
{
    return (x >= 0 && x < width_ && y >= 0 && y < height_);
}

float ObstacleDistanceGrid::getDistance(int x, int y) const
{
    if (!isCellInGrid(x, y)) return 0.0f;   // outside the map nothing is known: never drive there
    return distances_[y * width_ + x];
}

int8_t ObstacleDistanceGrid::getOccupancy(int x, int y) const
{
    if (!isCellInGrid(x, y)) return -1;  // unknown if out of bounds
    return occupancy_[y * width_ + x];
}

namespace {
// Squared distance transform of one row or column (Felzenszwalb and Huttenlocher 2012): d[q] = min over p of
// (q - p)^2 + f[p], found as the lower envelope of parabolas in linear time. The grid distance is separable, so doing
// all columns and then all rows gives the exact Euclidean result, unlike a breadth-first expansion (up to 8% off).
void transform1d(const float *f, float *d, int n, int stride, std::vector<int> &v, std::vector<float> &z)
{
    const float inf = std::numeric_limits<float>::infinity();
    int k = -1;
    for (int q = 0; q < n; ++q) {
        const float fq = f[q * stride];
        if (fq == inf) continue;
        float s = -inf;
        while (k >= 0) {
            const int p = v[k];
            s = ((fq + float(q) * q) - (f[p * stride] + float(p) * p)) / (2.0f * (q - p));
            if (s > z[k]) break;
            --k;
        }
        if (k < 0) s = -inf;
        ++k;
        v[k] = q; z[k] = s; z[k + 1] = inf;
    }
    if (k < 0) { for (int q = 0; q < n; ++q) d[q] = inf; return; }
    for (int q = 0, j = 0; q < n; ++q) {
        while (z[j + 1] < q) ++j;
        d[q] = float(q - v[j]) * (q - v[j]) + f[v[j] * stride];
    }
}
}  // namespace

void ObstacleDistanceGrid::computeDistances()
{
    const float inf = std::numeric_limits<float>::infinity();
    const size_t N = static_cast<size_t>(width_) * height_;
    wall_distances_.resize(N);
    for (size_t i = 0; i < N; ++i) wall_distances_[i] = occupancy_[i] >= kOccupied ? 0.0f : inf;

    const int m = std::max(width_, height_);
    std::vector<int> v(m + 1);
    std::vector<float> z(m + 2), d(m);
    for (int x = 0; x < width_; ++x) {
        transform1d(&wall_distances_[x], d.data(), height_, width_, v, z);
        for (int y = 0; y < height_; ++y) wall_distances_[y * width_ + x] = d[y];
    }
    for (int y = 0; y < height_; ++y) {
        float *row = &wall_distances_[y * width_];
        transform1d(row, d.data(), width_, 1, v, z);
        std::copy(d.begin(), d.begin() + width_, row);
    }
    const float far = resolution_ * std::hypot(width_, height_);   // a map without any wall
    for (auto &c : wall_distances_) c = (c == inf) ? far : resolution_ * std::sqrt(c);
}

void ObstacleDistanceGrid::applyDiscs()
{
    distances_ = wall_distances_;
    for (const auto &o : discs_)
        for (int y = 0; y < height_; ++y)
            for (int x = 0; x < width_; ++x) {
                const float r = std::max(0.0, std::hypot(cellX(x) - o.x, cellY(y) - o.y) - o.r);
                float &c = distances_[y * width_ + x];
                if (r < c) c = r;
            }
}
