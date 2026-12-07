// Continuous threat field: circular risk sources with a smooth falloff, plus
// hard no-fly polygons.
#pragma once

#include <cmath>
#include <string>
#include <vector>

#include "tapp/geometry.hpp"

namespace tapp {

// A circular hazard with peak intensity at its centre and zero influence at
// the radius. The cosine window is C1-continuous, so a path can graze the
// outer edge without a discontinuous cost jump.
struct ThreatZone {
    Vec2 center;
    double radius = 0.0;
    double peak = 1.0;
    std::string name;

    double intensity_at(Vec2 p) const {
        if (radius <= 0.0) {
            return 0.0;
        }
        const double r = distance(center, p) / radius;
        if (r >= 1.0) {
            return 0.0;
        }
        constexpr double pi = 3.14159265358979323846;
        return peak * 0.5 * (1.0 + std::cos(pi * r));
    }
};

struct NoFlyZone {
    std::string name;
    Polygon polygon;
};

// Union of threat sources and hard obstacles over a continuous 2-D domain.
class ThreatField {
public:
    void add_zone(const ThreatZone& zone) { zones_.push_back(zone); }
    void add_no_fly(const NoFlyZone& zone) { no_fly_.push_back(zone); }

    const std::vector<ThreatZone>& zones() const { return zones_; }
    const std::vector<NoFlyZone>& no_fly_zones() const { return no_fly_; }

    // Sum of all zone influences. Additive model: overlapping rings compound.
    double intensity(Vec2 p) const;

    // Hard constraint: true when p lies inside any no-fly polygon.
    bool blocked(Vec2 p) const;

    // Trapezoidal integral of intensity along [a, b] with `samples` intervals.
    double line_integral(Vec2 a, Vec2 b, int samples = 64) const;

    // Maximum intensity sampled along [a, b].
    double peak_along(Vec2 a, Vec2 b, int samples = 64) const;

    // True when the straight segment stays outside every no-fly polygon.
    bool segment_clear(Vec2 a, Vec2 b) const;

private:
    std::vector<ThreatZone> zones_;
    std::vector<NoFlyZone> no_fly_;
};

}  // namespace tapp
