#include "tapp/threat.hpp"

#include <algorithm>

namespace tapp {

double ThreatField::intensity(Vec2 p) const {
    double total = 0.0;
    for (const auto& zone : zones_) {
        total += zone.intensity_at(p);
    }
    return total;
}

bool ThreatField::blocked(Vec2 p) const {
    for (const auto& zone : no_fly_) {
        if (zone.polygon.contains(p)) {
            return true;
        }
    }
    return false;
}

double ThreatField::line_integral(Vec2 a, Vec2 b, int samples) const {
    if (samples < 1) {
        samples = 1;
    }
    const double length = distance(a, b);
    if (length <= 0.0) {
        return 0.0;
    }
    const double step = length / static_cast<double>(samples);
    double sum = 0.5 * (intensity(a) + intensity(b));
    for (int i = 1; i < samples; ++i) {
        sum += intensity(lerp(a, b, static_cast<double>(i) / static_cast<double>(samples)));
    }
    return sum * step;
}

double ThreatField::peak_along(Vec2 a, Vec2 b, int samples) const {
    if (samples < 1) {
        samples = 1;
    }
    double peak = std::max(intensity(a), intensity(b));
    for (int i = 1; i < samples; ++i) {
        peak = std::max(peak,
                        intensity(lerp(a, b, static_cast<double>(i) / static_cast<double>(samples))));
    }
    return peak;
}

bool ThreatField::segment_clear(Vec2 a, Vec2 b) const {
    for (const auto& zone : no_fly_) {
        if (zone.polygon.contains(a) || zone.polygon.contains(b) ||
            zone.polygon.touches_segment(a, b)) {
            return false;
        }
    }
    return true;
}

}  // namespace tapp
