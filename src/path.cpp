#include "tapp/path.hpp"

#include <algorithm>
#include <cmath>

namespace tapp {

double Path::length() const {
    double total = 0.0;
    for (std::size_t i = 1; i < points.size(); ++i) {
        total += distance(points[i - 1], points[i]);
    }
    return total;
}

SegmentExposure measure_segment(Vec2 a, Vec2 b, const ThreatField& field, double sample_step) {
    SegmentExposure result;
    const double len = distance(a, b);
    if (len <= 0.0) {
        result.peak = field.intensity(a);
        return result;
    }
    const double step = std::max(sample_step, 1e-6);
    const int samples = std::max(1, static_cast<int>(std::ceil(len / step)));
    const double ds = len / static_cast<double>(samples);

    double prev = field.intensity(a);
    result.peak = prev;
    for (int i = 1; i <= samples; ++i) {
        const double t = static_cast<double>(i) / static_cast<double>(samples);
        const double cur = field.intensity(lerp(a, b, t));
        result.integral += 0.5 * (prev + cur) * ds;
        result.peak = std::max(result.peak, cur);
        prev = cur;
    }
    return result;
}

PathMetrics evaluate(const Path& path, const ThreatField& field, double threat_weight,
                     double sample_step) {
    PathMetrics metrics;
    metrics.length = path.length();
    for (std::size_t i = 1; i < path.points.size(); ++i) {
        const SegmentExposure seg =
            measure_segment(path.points[i - 1], path.points[i], field, sample_step);
        metrics.exposure += seg.integral;
        metrics.peak = std::max(metrics.peak, seg.peak);
    }
    metrics.cost = metrics.length + threat_weight * metrics.exposure;
    return metrics;
}

double edge_cost(Vec2 a, Vec2 b, const ThreatField& field, double threat_weight) {
    const double len = distance(a, b);
    const double mean_intensity = 0.5 * (field.intensity(a) + field.intensity(b));
    return len * (1.0 + threat_weight * mean_intensity);
}

double PathMetrics::length_gain_vs(const PathMetrics& other) const {
    if (other.length <= 0.0) {
        return 0.0;
    }
    return (other.length - length) / other.length;
}

double PathMetrics::exposure_gain_vs(const PathMetrics& other) const {
    if (other.exposure <= 0.0) {
        return 0.0;
    }
    return (other.exposure - exposure) / other.exposure;
}

}  // namespace tapp
