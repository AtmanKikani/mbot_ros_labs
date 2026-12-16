#include "tag_map.hpp"
#include "utils.hpp"

#include <algorithm>
#include <cstdio>
#include <fstream>
#include <sstream>

namespace {
// Expected position error of a reading: grows with distance, and with turning (timing error x turn rate x range)
double sigma(const TagSighting& s) { return 0.01 + 0.03 * s.range + 0.05 * s.range * std::fabs(s.turn_rate); }
}  // namespace

bool TagMap::add(const TagSighting& s)
{
    if (s.id < id_min || s.id > id_max || !std::isfinite(s.x + s.y + s.yaw)) return false;
    if (s.range > range_max || s.range < 0.05 || s.incidence > incidence_max || std::fabs(s.turn_rate) > turn_rate_max) return false;
    auto& v = seen_[s.id];
    v.push_back(s);
    if (v.size() > 150) v.erase(std::max_element(v.begin(), v.end(), [](const auto& a, const auto& b) { return sigma(a) < sigma(b); }));
    return true;
}

std::optional<TagEstimate> TagMap::fuse(int id, const std::vector<TagSighting>& v) const
{
    if (v.empty()) return std::nullopt;
    // The place most readings agree on, then their weighted mean
    const TagSighting* centre = &v[0]; int most = -1;
    for (const auto& a : v) {
        const int n = static_cast<int>(std::count_if(v.begin(), v.end(), [&](const auto& b) { return std::hypot(a.x - b.x, a.y - b.y) < agree_radius; }));
        if (n > most) { most = n; centre = &a; }
    }
    double W = 0, x = 0, y = 0, c = 0, s = 0; std::vector<const TagSighting*> in;
    for (const auto& a : v) {
        if (std::hypot(a.x - centre->x, a.y - centre->y) >= agree_radius) continue;
        const double w = 1.0 / (sigma(a) * sigma(a)); W += w; x += w * a.x; y += w * a.y; c += w * std::cos(a.yaw); s += w * std::sin(a.yaw); in.push_back(&a);
    }
    TagEstimate e; e.id = id; e.x = x / W; e.y = y / W; e.yaw = std::atan2(s, c); e.count = static_cast<int>(in.size());
    double d2 = 0; for (auto* a : in) d2 += std::pow(a->x - e.x, 2) + std::pow(a->y - e.y, 2);
    e.spread = std::sqrt(d2 / in.size());
    // Seen from more than one pose? ID 10 is also the inner tag of tag 1, which reads five times too far away: only
    // moving the camera tells the two apart, turning doesn't.
    bool moved = false;
    for (size_t i = 0; i < in.size() && !moved; ++i) for (size_t j = 0; j < i && !moved; ++j) {
        const double t = std::hypot(in[i]->cam_x - in[j]->cam_x, in[i]->cam_y - in[j]->cam_y);
        moved = t > (id == 10 ? 0.06 : 0.03) || (id != 10 && std::fabs(angleDiff(in[i]->cam_yaw, in[j]->cam_yaw)) > 0.17);
    }
    e.confirmed = e.count >= min_sightings && e.count >= min_agree * v.size() && moved;
    return e;
}

std::optional<TagEstimate> TagMap::estimate(int id) const
{
    const auto it = seen_.find(id);
    const auto live = it == seen_.end() ? std::nullopt : fuse(id, it->second);
    if (live && live->confirmed) return live;
    const auto sv = saved_.find(id);
    if (sv != saved_.end()) return sv->second;
    return live;
}

std::vector<TagEstimate> TagMap::confirmed() const
{
    std::vector<TagEstimate> out;
    for (int id = id_min; id <= id_max; ++id) if (const auto e = estimate(id); e && e->confirmed) out.push_back(*e);
    return out;
}

std::vector<TagEstimate> TagMap::candidates() const
{
    std::vector<TagEstimate> out;
    for (int id = id_min; id <= id_max; ++id) if (const auto e = estimate(id); e && !e->confirmed) out.push_back(*e);
    return out;
}

bool TagMap::save(const std::string& file) const
{
    const std::string tmp = file + ".tmp";
    {
        std::ofstream f(tmp);
        f << "id,x,y,yaw,count\n";
        for (const auto& e : confirmed()) { char b[128]; std::snprintf(b, sizeof b, "%d,%.4f,%.4f,%.4f,%d\n", e.id, e.x, e.y, e.yaw, e.count); f << b; }
        f.flush();
        if (!f) return false;
    }
    return std::rename(tmp.c_str(), file.c_str()) == 0;      // never leaves a half-written file behind
}

bool TagMap::load(const std::string& file)
{
    std::ifstream f(file); std::string line;
    if (!f || !std::getline(f, line)) return false;
    saved_.clear();
    while (std::getline(f, line)) {
        std::replace(line.begin(), line.end(), ',', ' '); std::istringstream s(line); TagEstimate e;
        if (s >> e.id >> e.x >> e.y >> e.yaw >> e.count) { e.confirmed = true; saved_[e.id] = e; }
    }
    return true;
}

bool TagMap::inside(double x, double y, const double (&cx)[4], const double (&cy)[4])
{
    int pos = 0, neg = 0;
    for (int i = 0; i < 4; ++i) {
        const int j = (i + 1) % 4; const double s = (cx[j] - cx[i]) * (y - cy[i]) - (cy[j] - cy[i]) * (x - cx[i]);
        (s > 0 ? pos : neg)++;
    }
    return pos == 0 || neg == 0;
}
