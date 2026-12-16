#include "common/scan_slam.hpp"
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <fstream>
#include <sstream>

namespace {
double wrap(double a) { return std::remainder(a, 2 * M_PI); }

bool solve3(const double H[3][3], const double B[3], double D[3])
{
    auto det = [](const double A[3][3]) {
        return A[0][0] * (A[1][1] * A[2][2] - A[1][2] * A[2][1]) - A[0][1] * (A[1][0] * A[2][2] - A[1][2] * A[2][0]) + A[0][2] * (A[1][0] * A[2][1] - A[1][1] * A[2][0]); };
    const double d = det(H);
    if (std::fabs(d) < 1e-12) return false;
    for (int a = 0; a < 3; ++a) {
        double A[3][3];
        for (int r = 0; r < 3; ++r) for (int c = 0; c < 3; ++c) A[r][c] = c == a ? B[r] : H[r][c];
        D[a] = det(A) / d;
    }
    return true;
}
}  // namespace

Pose2 compose(const Pose2& a, const Pose2& b)
{
    const double c = std::cos(a.th), s = std::sin(a.th);
    return {a.x + c * b.x - s * b.y, a.y + s * b.x + c * b.y, wrap(a.th + b.th)};
}

Pose2 between(const Pose2& a, const Pose2& b)
{
    const double c = std::cos(a.th), s = std::sin(a.th), dx = b.x - a.x, dy = b.y - a.y;
    return {c * dx + s * dy, -s * dx + c * dy, wrap(b.th - a.th)};
}

// ---------------------------------------------------------------- PointMap
PointMap::PointMap(double size_m, double r) : res(r), W(static_cast<int>(size_m / r)) { clear(); }
void PointMap::clear() { n.assign(static_cast<size_t>(W) * W, 0.f); sx = sy = nx = ny = flat = n; }
int PointMap::ix(double v) const { return static_cast<int>(std::floor(v / res)) + W / 2; }

void PointMap::add(const std::vector<Pt2>& q)
{
    std::vector<int> touched, around;
    for (const auto& p : q) {
        const int a = ix(p.x), b = ix(p.y);
        if (a < 4 || b < 4 || a >= W - 4 || b >= W - 4) continue;
        const int c = b * W + a;
        if (n[c] < 60) { n[c] += 1; sx[c] += p.x; sy[c] += p.y; }
        touched.push_back(c);
    }
    for (int c : touched) for (int j = -1; j <= 1; ++j) for (int i = -1; i <= 1; ++i) around.push_back(c + j * W + i);
    std::sort(around.begin(), around.end());
    around.erase(std::unique(around.begin(), around.end()), around.end());
    for (int c : around) if (n[c] > 0) updateNormal(c);
}

// Real walls come out 3 to 4 cells thick. With a limit of 0.8 for flat and single hits counted, only 55 of 540 points were
// usable in places and scans went unmatched (lap_4, 2026-12-16). With 0.6 and without single hits: at least 530.
void PointMap::updateNormal(int c)      // direction of the wall through this cell, from the cells within 6 cm
{
    double S = 0, mx = 0, my = 0, xx = 0, xy = 0, yy = 0;
    for (int j = -3; j <= 3; ++j) for (int i = -3; i <= 3; ++i) {
        const int d = c + j * W + i;
        if (d < 0 || d >= W * W || n[d] <= 0 || (n[d] <= 1 && n[c] > 1)) continue;      // single stray hits make a wall look thick
        const double x = sx[d] / n[d], y = sy[d] / n[d];
        S++; mx += x; my += y; xx += x * x; xy += x * y; yy += y * y;
    }
    if (S < 4) { flat[c] = 0; return; }
    mx /= S; my /= S; xx = xx / S - mx * mx; xy = xy / S - mx * my; yy = yy / S - my * my;
    const double t = 0.5 * std::atan2(2 * xy, xx - yy), l1 = 0.5 * (xx + yy) + std::hypot(0.5 * (xx - yy), xy);
    nx[c] = -std::sin(t); ny[c] = std::cos(t); flat[c] = 1 - (xx + yy - l1) / std::max(1e-12, l1);
}

int PointMap::nearest(double x, double y, double gate, int min_count) const
{
    const int a = ix(x), b = ix(y), r = static_cast<int>(std::ceil(gate / res));
    if (a < r || b < r || a >= W - r || b >= W - r) return -1;
    double best_d = gate * gate; int best = -1;
    for (int j = -r; j <= r; ++j) for (int i = -r; i <= r; ++i) {
        const int c = (b + j) * W + a + i;
        if (n[c] < min_count) continue;
        const double dx = sx[c] / n[c] - x, dy = sy[c] / n[c] - y, d = dx * dx + dy * dy;
        if (d < best_d) { best_d = d; best = c; }
    }
    return best;
}

std::vector<float> PointMap::distanceField(double cap, int min_count) const
{
    // Two-pass chamfer distance: within a few percent, which is plenty for ranking candidates
    std::vector<float> d(n.size(), static_cast<float>(cap));
    const float s1 = res, s2 = res * std::sqrt(2.0);
    for (size_t c = 0; c < n.size(); ++c) if (n[c] >= min_count) d[c] = 0;
    for (int y = 1; y < W - 1; ++y) for (int x = 1; x < W - 1; ++x) {
        float& v = d[y * W + x]; const float* u = &d[(y - 1) * W + x];
        v = std::min({v, d[y * W + x - 1] + s1, u[0] + s1, u[-1] + s2, u[1] + s2});
    }
    for (int y = W - 2; y > 0; --y) for (int x = W - 2; x > 0; --x) {
        float& v = d[y * W + x]; const float* u = &d[(y + 1) * W + x];
        v = std::min({v, d[y * W + x + 1] + s1, u[0] + s1, u[-1] + s2, u[1] + s2});
    }
    return d;
}

bool PointMap::save(const std::string& file) const
{
    std::ofstream f(file, std::ios::binary);
    const int32_t h[2] = {0x4d415031, W}; const double r = res;
    f.write(reinterpret_cast<const char*>(h), 8); f.write(reinterpret_cast<const char*>(&r), 8);
    for (int32_t c = 0; c < W * W; ++c) if (n[c] > 0) { const float v[3] = {n[c], sx[c], sy[c]}; f.write(reinterpret_cast<const char*>(&c), 4); f.write(reinterpret_cast<const char*>(v), 12); }
    f.flush();
    return f.good();
}

bool PointMap::load(const std::string& file)
{
    std::ifstream f(file, std::ios::binary); int32_t h[2], c; double r; float v[3];
    if (!f.read(reinterpret_cast<char*>(h), 8) || !f.read(reinterpret_cast<char*>(&r), 8) || h[0] != 0x4d415031 || h[1] < 10 || h[1] > 5000) return false;
    W = h[1]; res = r; clear();
    while (f.read(reinterpret_cast<char*>(&c), 4) && f.read(reinterpret_cast<char*>(v), 12)) { if (c < 0 || c >= W * W) return false; n[c] = v[0]; sx[c] = v[1]; sy[c] = v[2]; }
    for (int k = 0; k < W * W; ++k) if (n[k] > 0) updateNormal(k);
    return true;
}

// ---------------------------------------------------------------- ScanSlam
ScanSlam::ScanSlam(double size, double res)
: map_(size + 2.0, 0.02), grid_(size, size, res, -size / 2, -size / 2) {}

std::vector<Pt2> ScanSlam::deskew(const float* r, size_t m, const Pose2& a, const Pose2& c, const Pose2& b)
{
    const Pose2 da = between(c, a), db = between(c, b);         // start and end of the scan, seen from its centre
    std::vector<Pt2> p; p.reserve(m);
    for (size_t k = 0; k < m; ++k) {
        const double d = r[k];
        if (!std::isfinite(d) || d < 0.12 || d > 12.0) continue;
        const double u = 2.0 * (m - 1 - k) / (m - 1) - 1.0, f = std::fabs(u); const Pose2& e = u < 0 ? da : db;   // newest ray first
        const double ang = 2 * M_PI * k / m + f * e.th;         // ranges[0] looks backwards at -pi, and the lidar is mounted turned by pi
        p.push_back({f * e.x + d * std::cos(ang), f * e.y + d * std::sin(ang)});
    }
    return p;
}

bool ScanSlam::align(const std::vector<Pt2>& p, Pose2& x, const double* sigma, const std::array<double, 2>& gates,
                     int iterations, int min_count, Track& out) const
{
    const Pose2 g = x; size_t used = 0; const double r2 = max_range * max_range;
    for (const auto& e : p) used += e.x * e.x + e.y * e.y < r2;
    const size_t stride = std::max<size_t>(1, used / 540);      // 540 points are enough
    for (double gate : gates) for (int it = 0; it < iterations; ++it) {
        double H[3][3] = {}, B[3] = {}, D[3], se = 0; int in = 0, tried = 0; const double c = std::cos(x.th), s = std::sin(x.th);
        for (size_t k = 0; k < p.size(); k += stride) {
            const auto& e = p[k];
            if (e.x * e.x + e.y * e.y > r2) continue;
            ++tried;
            const double rx = c * e.x - s * e.y, ry = s * e.x + c * e.y;
            const int q = map_.nearest(rx + x.x, ry + x.y, gate, min_count);
            if (q < 0 || map_.flat[q] < 0.6) continue;
            const double nx = map_.nx[q], ny = map_.ny[q], er = nx * (rx + x.x - map_.sx[q] / map_.n[q]) + ny * (ry + x.y - map_.sy[q] / map_.n[q]);
            const double J[3] = {nx, ny, ny * rx - nx * ry}, w = 1 / std::max(1.0, std::fabs(er) / 0.008);     // Huber at 8 mm
            for (int a = 0; a < 3; ++a) { B[a] += w * J[a] * er; for (int d = 0; d < 3; ++d) H[a][d] += w * J[a] * J[d]; }
            se += er * er; ++in;
        }
        out.inliers = in; out.inlier_fraction = tried ? double(in) / tried : 0; out.residual = in ? std::sqrt(se / in) : 0;
        if (in < 60) return false;
        if (sigma) {                                            // odometry prior; neighbouring rays are correlated: about 30 independent ones
            const double s2 = 0.004 * 0.004 * in / 30.0, e[3] = {x.x - g.x, x.y - g.y, wrap(x.th - g.th)};
            for (int a = 0; a < 3; ++a) { const double w = s2 / (sigma[a] * sigma[a]); H[a][a] += w; B[a] += w * e[a]; }
        }
        if (!solve3(H, B, D)) return false;
        x.x -= D[0]; x.y -= D[1]; x.th = wrap(x.th - D[2]);
        if (std::fabs(D[0]) + std::fabs(D[1]) < 2e-5 && std::fabs(D[2]) < 2e-5) break;
    }
    return true;
}

void ScanSlam::insert(const std::vector<Pt2>& scan)
{
    const double c = std::cos(x_.th), s = std::sin(x_.th), r2 = max_range * max_range;
    std::vector<Pt2> q; q.reserve(scan.size()); size_t k = 0;
    std::vector<std::pair<int, int>> hits, free;
    for (const auto& e : scan) {
        if (e.x * e.x + e.y * e.y > r2) continue;
        const Pt2 w{c * e.x - s * e.y + x_.x, s * e.x + c * e.y + x_.y};
        if (k++ % 2 == 0) q.push_back(w);
        const auto cells = bresenhamRayTrace(x_.x, x_.y, std::atan2(w.y - x_.y, w.x - x_.x), std::hypot(w.x - x_.x, w.y - x_.y), grid_);
        hits.push_back(cells.back()); free.insert(free.end(), cells.begin(), cells.end() - 1);
    }
    map_.add(q);
    // Each cell once per scan, and a cell that was hit is not also marked free: rays that graze a wall would erase it
    auto uniq = [](auto& v) { std::sort(v.begin(), v.end()); v.erase(std::unique(v.begin(), v.end()), v.end()); };
    uniq(hits); uniq(free);
    for (const auto& h : hits) grid_.markCellOccupied(h.first, h.second);
    for (const auto& f : free) if (!std::binary_search(hits.begin(), hits.end(), f)) grid_.markCellFree(f.first, f.second);
    if (clean_map || clean_copy) {
        const size_t N = static_cast<size_t>(grid_.getWidth()) * grid_.getHeight(); hits_.resize(N); passes_.resize(N);
        for (const auto& h : hits) if (const int i = grid_.gridToIndex(h.first, h.second); i >= 0 && hits_[i] < 65535) ++hits_[i];
        for (const auto& f : free) if (const int i = grid_.gridToIndex(f.first, f.second); i >= 0 && passes_[i] < 65535 && !std::binary_search(hits.begin(), hits.end(), f)) ++passes_[i];
    }
    key_ = x_; ++keyframes_;
}

ScanSlam::Track ScanSlam::process(const std::vector<Pt2>& scan, const Pose2& odom)
{
    Track t;
    if (!started_) {                                            // the first scan defines the map: robot at (0, 0, 0)
        x_ = {}; odom_ = odom; started_ = true; insert(scan); t.ok = true; t.inlier_fraction = 1; return t;
    }
    const Pose2 d = between(odom_, odom); odom_ = odom;
    const Pose2 guess = compose(x_, d); Pose2 x = guess;
    const double step = std::hypot(d.x, d.y), k = odom_sigma_scale;
    const double sp = k * (0.002 + 0.02 * step), sigma[3] = {sp, sp, k * (0.0015 + 0.01 * std::fabs(d.th))};
    t.ok = align(scan, x, sigma, {0.10, 0.05}, 8, localizing_ || keyframes_ >= 10 ? 2 : 1, t);
    if (t.ok && (std::hypot(x.x - guess.x, x.y - guess.y) > 0.08 || std::fabs(wrap(x.th - guess.th)) > 0.09)) t.ok = false;
    x_ = t.ok ? x : guess;
    if (localizing_ || !t.ok) return t;
    const Pose2 m = between(key_, x_); const double moved = std::hypot(m.x, m.y);
    if (moved > 0.03 || std::fabs(m.th) > 0.05) insert(scan);
    else if (keyframes_ < 8 && moved < 0.005 && ++still_ < 8) { const Pose2 keep = key_; insert(scan); key_ = keep; }   // standing at the start: a solid first view
    return t;
}

void ScanSlam::setPose(const Pose2& pose, const Pose2& odom) { x_ = key_ = pose; odom_ = odom; started_ = true; }

ScanSlam::Located ScanSlam::locate(const std::vector<Pt2>& scan) const
{
    Located L; constexpr double kCap = 0.30;
    const std::vector<float> D = map_.distanceField(kCap, 2);
    std::vector<Pt2> p; for (const auto& e : scan) if (e.x * e.x + e.y * e.y < max_range * max_range) p.push_back(e);
    if (p.size() < 100) return L;
    auto cost = [&](const Pose2& x, size_t rays) {
        const double c = std::cos(x.th), s = std::sin(x.th), step = std::max(1.0, double(p.size()) / rays); double sum = 0; int k = 0;
        for (double i = 0; i < p.size(); i += step, ++k) {
            const auto& e = p[static_cast<size_t>(i)]; const int a = map_.ix(c * e.x - s * e.y + x.x), b = map_.ix(s * e.x + c * e.y + x.y);
            sum += (a < 0 || b < 0 || a >= map_.W || b >= map_.W) ? kCap : D[b * map_.W + a];
        }
        return sum / k; };
    std::vector<Pt2> few; for (size_t i = 0; i < p.size(); i += std::max<size_t>(1, p.size() / 200)) few.push_back(p[i]);
    struct Cand { Pose2 x; double c; };
    std::vector<Cand> all;
    const auto occ = grid_.getOccupancyGrid(); const int w = grid_.getWidth(), h = grid_.getHeight(); const double r = grid_.getResolution(); const int st = std::max(1, int(std::lround(0.06 / r)));
    for (int j = 0; j < h; j += st) for (int i = 0; i < w; i += st) {
        const int v = occ[j * w + i]; if (v < 0 || v >= 50) continue;
        const double x = grid_.getOriginX() + (i + .5) * r, y = grid_.getOriginY() + (j + .5) * r; const int a = map_.ix(x), b = map_.ix(y);
        if (a < 0 || b < 0 || a >= map_.W || b >= map_.W || D[b * map_.W + a] < 0.08) continue;
        Cand best{{}, 1e9}, second{{}, 1e9};                    // the two best headings here
        for (int q = 0; q < 90; ++q) { const Pose2 X{x, y, q * M_PI / 45}; const double c = cost(X, 72);
            if (c < best.c) { if (std::fabs(wrap(best.x.th - X.th)) > 0.3) second = best; best = {X, c}; }
            else if (c < second.c && std::fabs(wrap(best.x.th - X.th)) > 0.3) second = {X, c}; }
        all.push_back(best); all.push_back(second);
    }
    std::sort(all.begin(), all.end(), [](const Cand& a, const Cand& b) { return a.c < b.c; });
    auto far = [](const Pose2& a, const Pose2& b, double d, double t) { return std::hypot(a.x - b.x, a.y - b.y) > d || std::fabs(wrap(a.th - b.th)) > t; };
    std::vector<Cand> top;
    for (const auto& c : all) { if (top.size() >= 60 || c.c > 0.29) break; if (std::all_of(top.begin(), top.end(), [&](const Cand& o) { return far(c.x, o.x, 0.12, 0.2); })) top.push_back(c); }
    for (auto& c : top) { Track t; Pose2 x = c.x; if (align(few, x, nullptr, {0.16, 0.06}, 12, 2, t) && !far(x, c.x, 0.4, 0.6)) c.x = x; c.c = cost(c.x, 360); }
    std::sort(top.begin(), top.end(), [](const Cand& a, const Cand& b) { return a.c < b.c; });
    if (top.empty()) return L;
    double second = kCap;
    for (const auto& c : top) if (far(c.x, top[0].x, 0.25, 0.35)) { second = c.c; break; }
    // In a small space the refinement can settle about 8 deg off with most points still near a wall (real maze, 2026-12-16).
    // So refine from a few headings around the best pose and keep the best fit.
    Track t; Pose2 x = top[0].x; double least = 1e9;
    for (const double turn : {0.0, -0.07, 0.07, -0.14, 0.14, -0.21, 0.21}) {
        Pose2 y = top[0].x; y.th = wrap(y.th + turn);
        if (!align(p, y, nullptr, {0.10, 0.05}, 14, 2, t) || far(y, top[0].x, 0.15, 0.33)) continue;
        if (const double v = cost(y, 720); v < least) { least = v; x = y; }
    }
    if (least > 1e8) align(p, x, nullptr, {0.06, 0.05}, 10, 2, t);
    // Sure when nearly all points lie on walls and the best pose elsewhere fits clearly worse. Real recordings: right answers had a
    // margin of 2.7 or more, wrong ones (in unmapped places) 1.2 at most.
    const double c = std::cos(x.th), s = std::sin(x.th); int on = 0;
    for (const auto& e : p) { const int a = map_.ix(c * e.x - s * e.y + x.x), b = map_.ix(s * e.x + c * e.y + x.y); on += a >= 0 && b >= 0 && a < map_.W && b < map_.W && D[b * map_.W + a] < 0.05; }
    L.pose = x; L.cost = std::min(least, top[0].c); L.margin = second / std::max(0.004, L.cost); L.inlier_fraction = double(on) / p.size();
    L.ok = L.margin > 1.8 && L.inlier_fraction > 0.75;
    return L;
}

// One stray hit in an unseen cell already counts as a wall in the grid, which drew ghost walls outside the course (acc1, 2026-12-16).
// With clean_map a wall needs several scans that agree, and only what the robot can reach from where it is gets drawn.
std::vector<int8_t> ScanSlam::picture() const
{
    if (hits_.empty()) return grid_.getOccupancyGrid();
    const int w = grid_.getWidth(), h = grid_.getHeight(), need = std::clamp(keyframes_ / 8, 1, 5);
    std::vector<int8_t> out(hits_.size(), -1); std::vector<int> todo;
    auto wall = [&](int i) { return hits_[i] >= need && hits_[i] * 4 >= passes_[i]; };
    const auto [x0, y0] = grid_.worldToGrid(x_.x, x_.y); const int start = grid_.gridToIndex(x0, y0);
    if (start < 0) return out;
    out[start] = 0; todo.push_back(start);
    while (!todo.empty()) {                                     // flood the free space; a wall stops it
        const int i = todo.back(), x = i % w, y = i / w; todo.pop_back();
        for (const auto& [dx, dy] : {std::pair{1, 0}, {-1, 0}, {0, 1}, {0, -1}}) {
            const int k = grid_.gridToIndex(x + dx, y + dy);
            if (k < 0 || out[k] >= 0) continue;
            if (wall(k)) out[k] = 100; else if (passes_[k] > 0) { out[k] = 0; todo.push_back(k); }
        }
    }
    const auto seen = out;                                      // walls are up to 2 cells thick, and closed at the corners
    for (int y = 1; y < h - 1; ++y) for (int x = 1; x < w - 1; ++x) { const int i = y * w + x; if (seen[i] != 100) continue;
        for (int b = -1; b <= 1; ++b) for (int a = -1; a <= 1; ++a) if (const int k = i + b * w + a; out[k] < 0 && wall(k)) out[k] = 100; }
    std::vector<char> done(out.size(), 0);                      // specks: wall bits of fewer than 5 connected cells (10 cm2)
    for (int i = 0; i < w * h; ++i) {
        if (out[i] != 100 || done[i]) continue;
        std::vector<int> bit{i}; done[i] = 1;
        for (size_t q = 0; q < bit.size(); ++q) for (int b = -1; b <= 1; ++b) for (int a = -1; a <= 1; ++a)
            if (const int k = grid_.gridToIndex(bit[q] % w + a, bit[q] / w + b); k >= 0 && out[k] == 100 && !done[k]) { done[k] = 1; bit.push_back(k); }
        if (bit.size() < 5) for (int k : bit) out[k] = 0;
    }
    return out;
}

bool ScanSlam::save(const std::string& dir) const
{
    const int w = grid_.getWidth(), h = grid_.getHeight();
    auto write = [&](const std::string& name, const std::vector<int8_t>& occ) {
        std::ofstream f(dir + name, std::ios::binary); f << "P5\n" << w << " " << h << "\n255\n";
        for (int y = h - 1; y >= 0; --y) for (int x = 0; x < w; ++x) { const int v = occ[y * w + x]; f.put(static_cast<char>(v < 0 ? 205 : v >= 50 ? 0 : 254)); }
        f.flush(); return f.good(); };
    const bool written = write("/map.pgm", clean_map ? picture() : grid_.getOccupancyGrid());
    if (clean_copy) write("/map_clean.pgm", picture());
    std::ofstream y(dir + "/map.yaml");
    y << "image: map.pgm\nmode: trinary\nresolution: " << grid_.getResolution() << "\norigin: [" << grid_.getOriginX() << ", " << grid_.getOriginY() << ", 0]\nnegate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n";
    y.flush();
    return written && y.good() && map_.save(dir + "/points.bin");
}

bool ScanSlam::load(const std::string& dir)
{
    std::ifstream f(dir + "/map.pgm", std::ios::binary); std::string magic; int w = 0, h = 0, m = 0;
    if (!(f >> magic >> w >> h >> m) || magic != "P5" || w < 10 || h < 10 || w > 4000 || h > 4000) return false;
    f.get();
    std::ifstream yf(dir + "/map.yaml"); std::string line; double res = 0, ox = 0, oy = 0;
    while (std::getline(yf, line)) {
        if (line.rfind("resolution:", 0) == 0) res = std::stod(line.substr(11));
        if (line.rfind("origin:", 0) == 0 && std::sscanf(line.c_str(), "origin: [%lf, %lf", &ox, &oy) != 2) return false;
    }
    if (res <= 0) return false;
    grid_ = OccupancyGrid(w * res + res / 2, h * res + res / 2, res, ox, oy);
    for (int y = h - 1; y >= 0; --y) for (int x = 0; x < w; ++x) {
        const int v = f.get(); if (v == EOF) return false;
        if (v < 100) for (int k = 0; k < 5; ++k) grid_.markCellOccupied(x, y);
        else if (v > 220) for (int k = 0; k < 5; ++k) grid_.markCellFree(x, y);
    }
    return map_.load(dir + "/points.bin");
}
