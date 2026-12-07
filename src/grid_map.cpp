#include "tapp/grid_map.hpp"

#include <algorithm>
#include <cmath>

namespace tapp {

GridMap::GridMap(int width, int height, double cell_size, Vec2 origin)
    : width_(std::max(0, width)),
      height_(std::max(0, height)),
      cell_size_(cell_size > 0.0 ? cell_size : 1.0),
      origin_(origin),
      blocked_(static_cast<std::size_t>(std::max(0, width)) *
                   static_cast<std::size_t>(std::max(0, height)),
               0) {}

namespace {

bool segment_hits_rect(Vec2 a, Vec2 b, Vec2 lo, Vec2 hi) {
    const Vec2 corners[4] = {{lo.x, lo.y}, {hi.x, lo.y}, {hi.x, hi.y}, {lo.x, hi.y}};
    for (int i = 0; i < 4; ++i) {
        if (segments_intersect(a, b, corners[i], corners[(i + 1) % 4])) {
            return true;
        }
    }
    return false;
}

}  // namespace

GridMap GridMap::from_field(const ThreatField& field, int width, int height, double cell_size,
                            Vec2 origin) {
    GridMap map(width, height, cell_size, origin);
    if (map.cell_count() <= 0) {
        return map;
    }

    for (int iy = 0; iy < map.height(); ++iy) {
        for (int ix = 0; ix < map.width(); ++ix) {
            const Vec2 centre = map.cell_center(ix, iy);
            bool block = field.blocked(centre);

            if (!block) {
                const double half = map.cell_size() * 0.5;
                const Vec2 lo{centre.x - half, centre.y - half};
                const Vec2 hi{centre.x + half, centre.y + half};
                for (const auto& zone : field.no_fly_zones()) {
                    const auto& verts = zone.polygon.vertices();
                    for (std::size_t v = 0; v < verts.size() && !block; ++v) {
                        const Vec2 p0 = verts[v];
                        const Vec2 p1 = verts[(v + 1) % verts.size()];
                        const bool inside_cell = p0.x >= lo.x && p0.x <= hi.x && p0.y >= lo.y &&
                                                 p0.y <= hi.y;
                        if (inside_cell || segment_hits_rect(p0, p1, lo, hi)) {
                            block = true;
                        }
                    }
                    if (block) {
                        break;
                    }
                }
            }

            if (block) {
                map.blocked_[static_cast<std::size_t>(iy * map.width() + ix)] = 1;
            }
        }
    }
    return map;
}

bool GridMap::blocked(int ix, int iy) const {
    if (!in_bounds(ix, iy)) {
        return true;
    }
    return blocked_[static_cast<std::size_t>(iy * width_ + ix)] != 0;
}

bool GridMap::blocked_at(Vec2 p) const {
    const auto [ix, iy] = to_cell(p);
    return blocked(ix, iy);
}

Vec2 GridMap::cell_center(int ix, int iy) const {
    return {origin_.x + (static_cast<double>(ix) + 0.5) * cell_size_,
            origin_.y + (static_cast<double>(iy) + 0.5) * cell_size_};
}

std::pair<int, int> GridMap::to_cell(Vec2 p) const {
    if (!std::isfinite(p.x) || !std::isfinite(p.y)) {
        return {-1, -1};
    }
    const double fx = std::floor((p.x - origin_.x) / cell_size_);
    const double fy = std::floor((p.y - origin_.y) / cell_size_);
    if (!std::isfinite(fx) || !std::isfinite(fy) || fx < -1.0 || fy < -1.0 ||
        fx > static_cast<double>(width_) || fy > static_cast<double>(height_)) {
        return {-1, -1};
    }
    return {static_cast<int>(fx), static_cast<int>(fy)};
}

Vec2 GridMap::clamp_to_bounds(Vec2 p) const {
    const double max_x = origin_.x + static_cast<double>(width_) * cell_size_;
    const double max_y = origin_.y + static_cast<double>(height_) * cell_size_;
    return {std::clamp(p.x, origin_.x, max_x), std::clamp(p.y, origin_.y, max_y)};
}

bool GridMap::segment_clear(Vec2 a, Vec2 b) const {
    const double len = distance(a, b);
    const int samples =
        std::max(1, static_cast<int>(std::ceil(len / (cell_size_ / 3.0))));
    for (int i = 0; i <= samples; ++i) {
        const double t = static_cast<double>(i) / static_cast<double>(samples);
        if (blocked_at(lerp(a, b, t))) {
            return false;
        }
    }
    return true;
}

int GridMap::blocked_cells() const {
    int count = 0;
    for (unsigned char c : blocked_) {
        count += c != 0 ? 1 : 0;
    }
    return count;
}

}  // namespace tapp
