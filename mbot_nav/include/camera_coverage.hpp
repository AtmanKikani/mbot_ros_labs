#pragma once

#include "reach_map.hpp"
#include "utils.hpp"

#include <algorithm>
#include <array>
#include <cstdint>
#include <unordered_map>
#include <vector>

// Remembers which wall surfaces the camera has seen well enough to have read a tag on them, and finds the walls it
// hasn't. The lidar sees 360 deg and 12 m, the camera a narrow cone and about 1 m, so a finished map can still hide tags.
class CameraCoverage
{
public:
    double half_view = 0.42;       // rad: half the horizontal view (about 50 deg in all, a little less than the lens)
    double range_min = 0.15;       // m: closer, the tag doesn't fit in the picture
    double range_max = 1.0;        // m
    double incidence_max = 0.87;   // rad between the view line and the wall's normal. Robot, 2026-12-16: 97% read under 30 deg, 8% beyond 60
    double lens_half_view = 0.50;  // rad, calibrated
    double tag_half_width = 0.045; // m
    int    frames_needed = 4;
    double plan_range = 0.9;       // m: stricter values for choosing where to go
    double plan_incidence = 0.79;  // rad

    struct Hit { int x, y; double range, incidence; int face; };    // face: 0-7, which way this side of the wall looks

    // One picture taken at (x, y, yaw). A wall counts as seen after `frames_needed` pictures, because a tag needs that many
    // readings to be confirmed: a glimpse while driving past isn't enough.
    void mark(const ObstacleDistanceGrid& g, double x, double y, double yaw)
    {
        ++frame_;
        for (double a = -half_view; a <= half_view; a += 0.0175) {
            Hit h;
            if (!cast(g, x, y, yaw + a, range_max, h) || h.range < range_min || h.incidence > incidence_max) continue;
            if (std::fabs(a) > lens_half_view - tag_half_width / h.range) continue;      // a tag here would be cut off by the picture's edge
            markCell(g, h, false);
        }
    }
    void forget() { std::fill(seen_.begin(), seen_.end(), 0); count_.clear(); }
    // Don't come back for walls that a turn here should have shown but didn't. Walls seen too obliquely stay open.
    void giveUp(const ObstacleDistanceGrid& g, double x, double y)
    {
        for (double a = 0; a < 2 * M_PI; a += 0.0175) { Hit h; if (cast(g, x, y, a, plan_range + 0.06, h) && h.incidence <= plan_incidence + 0.09) markCell(g, h, true); }
    }
    // Metres of unseen wall that a full turn at (x, y) would show. dirs: the headings to look at.
    double gain(const ObstacleDistanceGrid& g, double x, double y, double cam_offset, std::vector<double>* dirs = nullptr) const
    {
        constexpr double da = 2 * M_PI / 180; double sum = 0;
        for (int k = 0; k < 180; ++k) {
            const double a = k * da; Hit h;
            if (!cast(g, x + cam_offset * std::cos(a), y + cam_offset * std::sin(a), a, plan_range, h)) continue;
            if (h.range < range_min || h.incidence > plan_incidence || seen(g, h)) continue;
            sum += h.range * da / std::max(0.4, std::cos(h.incidence));
            if (dirs) dirs->push_back(a);
        }
        return sum;
    }
    // Smallest signed turn from heading `yaw` that brings every direction into view (0 if nothing to look at)
    double sweepAngle(const std::vector<double>& dirs, double yaw) const
    {
        const double m = 0.6 * half_view; double ccw = 0, cw = 0;
        for (double d : dirs) {
            const double r = angleDiff(d, yaw);
            if (std::fabs(r) <= m) continue;
            const double p = r > 0 ? r : r + 2 * M_PI;      // 0 .. 2 pi, anticlockwise
            ccw = std::max(ccw, p - m); cw = std::max(cw, 2 * M_PI - p - m);
        }
        return ccw <= cw ? ccw : -cw;
    }
    bool seen(const ObstacleDistanceGrid& g, const Hit& h) const { const long k = key(worldX(g, h.x), worldY(g, h.y)); return k < 0 || (seen_[k] >> h.face & 1); }

private:
    static double worldX(const ObstacleDistanceGrid& g, int i) { return gridtools::worldX(g, i); }
    static double worldY(const ObstacleDistanceGrid& g, int j) { return gridtools::worldY(g, j); }

    // First wall cell along a ray. Unknown space stops the ray without a hit.
    static bool cast(const ObstacleDistanceGrid& g, double x, double y, double a, double rmax, Hit& h)
    {
        const double step = 0.5 * g.getResolution(), c = std::cos(a), s = std::sin(a);
        for (double r = 0.04; r <= rmax; r += step) {
            const int i = gridtools::cellX(g, x + r * c), j = gridtools::cellY(g, y + r * s), o = g.getOccupancy(i, j);
            if (o < 0) return false;
            if (o >= gridtools::kOccupied) { h = {i, j, r, 0.0, 0}; surface(g, a, h); return true; }
        }
        return false;
    }
    // Wall direction from a line fit through the wall cells within 10 cm: how obliquely the ray meets it, and which
    // side it sees. Walls are thin, and a tag on one side can't be seen from the other.
    static void surface(const ObstacleDistanceGrid& g, double a, Hit& h)
    {
        const int r = std::max(2, static_cast<int>(std::lround(0.10 / g.getResolution()))); double n = 0, mx = 0, my = 0, xx = 0, xy = 0, yy = 0;
        for (int j = -r; j <= r; ++j) for (int i = -r; i <= r; ++i)
            if (g.getOccupancy(h.x + i, h.y + j) >= gridtools::kOccupied) { n++; mx += i; my += j; xx += i * i; xy += i * j; yy += j * j; }
        double normal = a + M_PI;                                        // towards the camera
        if (n >= 4) {
            mx /= n; my /= n;
            normal = 0.5 * std::atan2(2 * (xy / n - mx * my), (xx / n - mx * mx) - (yy / n - my * my)) + M_PI_2;
            if (std::cos(normal - a) > 0) normal += M_PI;
        }
        h.incidence = std::fabs(angleDiff(normal, a + M_PI));
        h.face = ((static_cast<int>(std::lround(normal / M_PI_4)) % 8) + 8) % 8;
    }
    void markCell(const ObstacleDistanceGrid& g, const Hit& h, bool at_once)
    {
        const uint8_t bits = (1 << h.face) | (1 << ((h.face + 1) % 8)) | (1 << ((h.face + 7) % 8));
        for (int j = -2; j <= 2; ++j) for (int i = -2; i <= 2; ++i) {
            const long k = key(worldX(g, h.x + i), worldY(g, h.y + j)); if (k < 0) continue;
            if (at_once) { seen_[k] |= bits; continue; }
            if ((seen_[k] & bits) == bits) continue;
            auto& c = count_[k];
            for (int f = 0; f < 8; ++f) {
                if (!(bits >> f & 1) || c.last[f] == frame_) continue;                   // each picture counts once
                c.last[f] = frame_; if (++c.n[f] >= frames_needed) seen_[k] |= 1 << f;
            }
        }
    }
    struct Count { std::array<uint32_t, 8> last{}; std::array<uint8_t, 8> n{}; };
    std::unordered_map<long, Count> count_; uint32_t frame_ = 0;
    // Own fixed 24 x 24 m grid, so a map that grows or moves its corner doesn't lose what was seen
    static constexpr int kN = 1200; static constexpr double kRes = 0.02;
    static long key(double x, double y)
    {
        const int i = static_cast<int>(std::floor(x / kRes)) + kN / 2, j = static_cast<int>(std::floor(y / kRes)) + kN / 2;
        return (i < 0 || j < 0 || i >= kN || j >= kN) ? -1 : static_cast<long>(j) * kN + i;
    }
    std::vector<uint8_t> seen_ = std::vector<uint8_t>(static_cast<size_t>(kN) * kN, 0);
};
