// Path representation and the metrics reported by the CLI.
#pragma once

#include <cstddef>
#include <vector>

#include "tapp/geometry.hpp"
#include "tapp/threat.hpp"

namespace tapp {

struct Path {
    std::vector<Vec2> points;

    bool empty() const { return points.size() < 2; }
    double length() const;
};

struct PathMetrics {
    double length = 0.0;    // metres
    double exposure = 0.0;  // line integral of threat intensity, intensity * m
    double peak = 0.0;      // worst intensity sampled on the path
    double cost = 0.0;      // length + weight * exposure (planner objective)

    // Fraction of length saved relative to `other`, positive when shorter.
    double length_gain_vs(const PathMetrics& other) const;
    double exposure_gain_vs(const PathMetrics& other) const;
};

PathMetrics evaluate(const Path& path, const ThreatField& field, double threat_weight,
                     double sample_step = 0.25);

// Line integral and peak over a single segment, using a fixed sample spacing.
struct SegmentExposure {
    double integral = 0.0;
    double peak = 0.0;
};
SegmentExposure measure_segment(Vec2 a, Vec2 b, const ThreatField& field,
                                double sample_step = 0.25);

// Objective used by both planners for one straight edge:
//   cost = length * (1 + weight * mean intensity at the endpoints)
// so detouring around a ring is worth it once the saved exposure outweighs the
// extra distance.
double edge_cost(Vec2 a, Vec2 b, const ThreatField& field, double threat_weight);

}  // namespace tapp
