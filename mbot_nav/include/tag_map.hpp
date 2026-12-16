#pragma once

#include <map>
#include <optional>
#include <string>
#include <vector>

// One reading of one tag, already in the map frame
struct TagSighting {
    int id{0};
    double x{0}, y{0}, yaw{0};                  // tag centre, and the direction its face points
    double cam_x{0}, cam_y{0}, cam_yaw{0};      // where the camera was
    double range{0}, incidence{0}, turn_rate{0};// m, rad off the tag's normal, rad/s of the robot
};

struct TagEstimate {
    int id{0};
    double x{0}, y{0}, yaw{0};
    int count{0};                               // sightings that agree
    double spread{0};                           // m, RMS of those around the mean
    bool confirmed{false};
};

// Fuses tag readings into tag positions. A tag is confirmed when several readings, from more than one camera pose,
// agree on one place. A wrongly scaled or misread tag moves about as the robot moves, so it never is.
class TagMap
{
public:
    double range_max = 1.3;         // m
    double incidence_max = 1.05;    // rad
    double turn_rate_max = 1.2;     // rad/s: faster, timing errors and blur spoil the reading
    double agree_radius = 0.12;     // m
    int    min_sightings = 4;
    double min_agree = 0.6;         // share of all readings of this tag that must agree
    int    id_min = 1, id_max = 10;

    bool add(const TagSighting& s);                         // false if rejected
    std::optional<TagEstimate> estimate(int id) const;      // own readings if confirmed, else the saved position, else a guess
    std::vector<TagEstimate> confirmed() const;             // ascending ID
    std::vector<TagEstimate> candidates() const;            // seen, but not confirmed yet
    void drop(int id) { seen_.erase(id); }

    bool save(const std::string& file) const;
    bool load(const std::string& file);

    // True if (x, y) lies inside the quadrilateral: finds the inner tag of a nested tag
    static bool inside(double x, double y, const double (&cx)[4], const double (&cy)[4]);

private:
    std::optional<TagEstimate> fuse(int id, const std::vector<TagSighting>& v) const;
    std::map<int, std::vector<TagSighting>> seen_;
    std::map<int, TagEstimate> saved_;
};
