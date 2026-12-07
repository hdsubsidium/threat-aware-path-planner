// Basic 2-D geometry used by the planner: vectors, segments and polygons.
#pragma once

#include <algorithm>
#include <cmath>
#include <limits>
#include <vector>

namespace tapp {

struct Vec2 {
    double x = 0.0;
    double y = 0.0;

    constexpr Vec2() = default;
    constexpr Vec2(double x_, double y_) : x(x_), y(y_) {}

    Vec2 operator+(const Vec2& o) const { return {x + o.x, y + o.y}; }
    Vec2 operator-(const Vec2& o) const { return {x - o.x, y - o.y}; }
    Vec2 operator*(double s) const { return {x * s, y * s}; }
    Vec2 operator/(double s) const { return {x / s, y / s}; }
    Vec2& operator+=(const Vec2& o) { x += o.x; y += o.y; return *this; }
    bool operator==(const Vec2& o) const { return x == o.x && y == o.y; }
    bool operator!=(const Vec2& o) const { return !(*this == o); }
};

inline double dot(Vec2 a, Vec2 b) { return a.x * b.x + a.y * b.y; }
inline double cross(Vec2 a, Vec2 b) { return a.x * b.y - a.y * b.x; }
inline double norm(Vec2 v) { return std::sqrt(dot(v, v)); }
inline double distance(Vec2 a, Vec2 b) { return norm(b - a); }
inline Vec2 lerp(Vec2 a, Vec2 b, double t) { return a + (b - a) * t; }

inline Vec2 normalized(Vec2 v) {
    const double n = norm(v);
    return n > 0.0 ? v / n : Vec2{};
}

// Closest point to p on segment [a, b].
inline Vec2 closest_point_on_segment(Vec2 p, Vec2 a, Vec2 b) {
    const Vec2 ab = b - a;
    const double denom = dot(ab, ab);
    if (denom <= 0.0) {
        return a;
    }
    double t = dot(p - a, ab) / denom;
    t = std::clamp(t, 0.0, 1.0);
    return a + ab * t;
}

inline double point_segment_distance(Vec2 p, Vec2 a, Vec2 b) {
    return distance(p, closest_point_on_segment(p, a, b));
}

inline double orient(Vec2 a, Vec2 b, Vec2 c) {
    return cross(b - a, c - a);
}

inline bool on_segment(Vec2 a, Vec2 b, Vec2 p) {
    return std::min(a.x, b.x) <= p.x && p.x <= std::max(a.x, b.x) &&
           std::min(a.y, b.y) <= p.y && p.y <= std::max(a.y, b.y);
}

// True when the two closed segments share at least one point.
inline bool segments_intersect(Vec2 a, Vec2 b, Vec2 c, Vec2 d) {
    const double o1 = orient(a, b, c);
    const double o2 = orient(a, b, d);
    const double o3 = orient(c, d, a);
    const double o4 = orient(c, d, b);

    constexpr double eps = 1e-12;
    if (((o1 > eps && o2 < -eps) || (o1 < -eps && o2 > eps)) &&
        ((o3 > eps && o4 < -eps) || (o3 < -eps && o4 > eps))) {
        return true;
    }
    if (std::abs(o1) <= eps && on_segment(a, b, c)) return true;
    if (std::abs(o2) <= eps && on_segment(a, b, d)) return true;
    if (std::abs(o3) <= eps && on_segment(c, d, a)) return true;
    if (std::abs(o4) <= eps && on_segment(c, d, b)) return true;
    return false;
}

// Simple polygon with vertices in order. No self-intersections assumed.
class Polygon {
public:
    Polygon() = default;
    explicit Polygon(std::vector<Vec2> vertices) : vertices_(std::move(vertices)) {}

    const std::vector<Vec2>& vertices() const { return vertices_; }
    void add(Vec2 v) { vertices_.push_back(v); }
    bool valid() const { return vertices_.size() >= 3; }

    // Ray-casting point-in-polygon test. Points exactly on an edge are not
    // considered inside; for occupancy mapping that is the safe choice because
    // the rasterizer additionally marks cells touched by polygon edges.
    bool contains(Vec2 p) const {
        if (!valid()) {
            return false;
        }
        bool inside = false;
        const std::size_t n = vertices_.size();
        for (std::size_t i = 0, j = n - 1; i < n; j = i++) {
            const Vec2 a = vertices_[i];
            const Vec2 b = vertices_[j];
            if ((a.y > p.y) != (b.y > p.y)) {
                const double x_cross = (b.x - a.x) * (p.y - a.y) / (b.y - a.y) + a.x;
                if (p.x < x_cross) {
                    inside = !inside;
                }
            }
        }
        return inside;
    }

    double area() const {
        double twice = 0.0;
        const std::size_t n = vertices_.size();
        for (std::size_t i = 0, j = n - 1; i < n; j = i++) {
            twice += cross(vertices_[j], vertices_[i]);
        }
        return std::abs(twice) * 0.5;
    }

    bool touches_segment(Vec2 a, Vec2 b) const {
        const std::size_t n = vertices_.size();
        if (n < 2) {
            return false;
        }
        if (contains(a) || contains(b)) {
            return true;
        }
        for (std::size_t i = 0, j = n - 1; i < n; j = i++) {
            if (segments_intersect(a, b, vertices_[j], vertices_[i])) {
                return true;
            }
        }
        return false;
    }

private:
    std::vector<Vec2> vertices_;
};

}  // namespace tapp
