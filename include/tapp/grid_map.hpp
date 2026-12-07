// Uniform occupancy grid derived from the analytic threat field.
#pragma once

#include <utility>
#include <vector>

#include "tapp/geometry.hpp"
#include "tapp/threat.hpp"

namespace tapp {

class GridMap {
public:
    GridMap() = default;
    GridMap(int width, int height, double cell_size, Vec2 origin);

    // Rasterizes no-fly polygons. A cell is blocked when its centre is inside
    // a polygon, or when a polygon edge crosses the cell rectangle (so thin
    // walls cannot leak between cell centres).
    static GridMap from_field(const ThreatField& field, int width, int height,
                              double cell_size, Vec2 origin = {});

    int width() const { return width_; }
    int height() const { return height_; }
    double cell_size() const { return cell_size_; }
    Vec2 origin() const { return origin_; }
    int cell_count() const { return width_ * height_; }

    bool in_bounds(int ix, int iy) const {
        return ix >= 0 && iy >= 0 && ix < width_ && iy < height_;
    }
    bool blocked(int ix, int iy) const;              // out of bounds counts blocked
    bool blocked_at(Vec2 p) const;                   // world coordinates
    Vec2 cell_center(int ix, int iy) const;
    std::pair<int, int> to_cell(Vec2 p) const;
    Vec2 clamp_to_bounds(Vec2 p) const;

    // Dense sampling along the segment at cell_size/3; false on any blocked
    // sample or when either endpoint is blocked.
    bool segment_clear(Vec2 a, Vec2 b) const;

    int blocked_cells() const;

private:
    int width_ = 0;
    int height_ = 0;
    double cell_size_ = 1.0;
    Vec2 origin_;
    std::vector<unsigned char> blocked_;
};

}  // namespace tapp
