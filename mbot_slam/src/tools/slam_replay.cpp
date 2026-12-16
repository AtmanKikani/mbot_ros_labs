// Offline test of common/scan_slam on a recording (.bin from extract.py, see Checkpoint 3/bench/20261216_slam_audit).
//   slam_replay in.bin out.est [seconds] [offset of the scan centre, default as slam_node] [folder for the map]
// Then searches the finished map with scans from the drive, as after a restart (they are also in the map: optimistic).
//   env SEARCHES=40: how many searches. SPLIT=0.6: map only the first 60% and search with scans from the rest
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include "common/scan_slam.hpp"
struct Bag { int n, m, k; std::vector<double> st, tf; std::vector<float> r; };
static Bag load(const char* p)
{
    Bag b; FILE* f = std::fopen(p, "rb"); int h[3];
    if (!f || std::fread(h, 4, 3, f) != 3) std::exit(1);
    b.n = h[0]; b.m = h[1]; b.k = h[2]; b.st.resize(3 * b.n); b.r.resize(size_t(b.n) * b.m); b.tf.resize(5 * size_t(b.k));
    if (std::fread(b.st.data(), 8, b.st.size(), f) != b.st.size() || std::fread(b.r.data(), 4, b.r.size(), f) != b.r.size() || std::fread(b.tf.data(), 8, b.tf.size(), f) != b.tf.size()) std::exit(1);
    std::fclose(f); return b;
}
static Pose2 odomAt(const Bag& b, double t)
{
    int lo = 0, hi = b.k - 1; while (hi - lo > 1) { const int q = (lo + hi) / 2; (b.tf[5 * q] < t ? lo : hi) = q; }
    const double *a = &b.tf[5 * lo], *c = &b.tf[5 * hi], u = std::clamp((t - a[0]) / std::max(1e-9, c[0] - a[0]), -1.0, 1.5);
    return {a[2] + u * (c[2] - a[2]), a[3] + u * (c[3] - a[3]), a[4] + u * std::remainder(c[4] - a[4], 2 * M_PI)};
}
int main(int argc, char** argv)
{
    if (argc < 3) { std::puts("slam_replay in.bin out.est [seconds] [centre offset] [map folder]"); return 1; }
    const Bag b = load(argv[1]); const double tmax = argc > 3 ? std::atof(argv[3]) : 1e9, off = argc > 4 ? std::atof(argv[4]) : -1;
    const char* sp = std::getenv("SPLIT"); int n = 0; while (n < b.n && b.st[3 * n] - b.st[0] <= tmax) ++n; const int mapped = sp ? int(n * std::atof(sp)) : n;
    ScanSlam slam; FILE* fo = std::fopen(argv[2], "wb"); std::vector<double> ms; std::vector<Pose2> X(n); int bad = 0;
    auto points = [&](int i, Pose2& c) { const double T = b.st[3 * i + 1], t = b.st[3 * i] + (off >= -0.5 ? off : std::clamp(T / 2 - 0.043, 0.0, 0.05)); c = odomAt(b, t);
        return ScanSlam::deskew(&b.r[size_t(i) * b.m], b.m, odomAt(b, t - T / 2), c, odomAt(b, t + T / 2)); };
    for (int i = 0; i < n; ++i) {
        const auto t0 = std::chrono::steady_clock::now(); Pose2 c; const auto p = points(i, c); if (i == mapped) slam.setLocalizing(true);
        const auto t = slam.process(p, c); bad += !t.ok; X[i] = slam.pose(); ms.push_back(std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count());
        const double T = b.st[3 * i + 1], row[5] = {0, b.st[3 * i] + (off >= -0.5 ? off : std::clamp(T / 2 - 0.043, 0.0, 0.05)), X[i].x, X[i].y, X[i].th}; std::fwrite(row, 8, 5, fo);
    }
    std::fclose(fo); if (argc > 5 && !slam.save(argv[5])) std::puts("could not save the map");
    ScanSlam loaded; const ScanSlam& S = argc > 5 && loaded.load(argv[5]) ? loaded : slam;
    int q = 0, right = 0, sure = 0, wrong = 0; double worst = 0, tl = 0, lo = 1e9; const int from = sp ? mapped : 5; const char* se = std::getenv("SEARCHES"); const int want = se ? std::atoi(se) : 40;
    for (int i = from; want > 0 && i < n; i += std::max(1, (n - from) / want)) {
        Pose2 c; const auto p = points(i, c); const auto t0 = std::chrono::steady_clock::now(); const auto L = S.locate(p); tl += std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
        const Pose2 e = between(X[i], L.pose); const double d = std::hypot(e.x, e.y); const bool good = d < 0.10 && std::fabs(e.th) < 0.10;
        ++q; right += good; sure += L.ok; wrong += L.ok && !good; if (good) { worst = std::max(worst, d); lo = std::min(lo, L.margin); }
    }
    std::sort(ms.begin(), ms.end()); double sum = 0; for (double v : ms) sum += v;
    std::printf("%-26s end %+6.1f %+6.1f cm %+6.2f deg | %.1f ms mean, %.1f max | %d unmatched of %d, %d keyframes | search: %d/%d right, %d sure, %d SURE BUT WRONG, worst %.1f cm, least margin %.1f, %.0f ms\n",
                argv[1], 100 * X.back().x, 100 * X.back().y, X.back().th * 57.2958, sum / ms.size(), ms.back(), bad, n, slam.keyframes(), right, q, sure, wrong, 100 * worst, lo, tl / std::max(1, q));
}
