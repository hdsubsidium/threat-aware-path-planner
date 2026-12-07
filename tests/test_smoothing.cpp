#include "test_harness.hpp"

#include <algorithm>
#include <vector>

#include "tapp/smoothing.hpp"

using tapp::GridMap;
using tapp::NoFlyZone;
using tapp::Path;
using tapp::Polygon;
using tapp::SmoothOptions;
using tapp::ThreatField;
using tapp::ThreatZone;
using tapp::Vec2;

namespace {

ThreatField wall_field() {
    ThreatField field;
    NoFlyZone wall;
    wall.polygon = Polygon({{28, 0}, {32, 0}, {32, 26}, {28, 26}});
    field.add_no_fly(wall);
    return field;
}

bool all_segments_clear(const Path& path, const GridMap& map) {
    for (std::size_t i = 1; i < path.points.size(); ++i) {
        if (!map.segment_clear(path.points[i - 1], path.points[i])) {
            return false;
        }
    }
    return true;
}

}  // namespace

TEST_CASE(path_length_and_metrics) {
    const ThreatField field;
    Path path;
    path.points = {{0, 0}, {3, 4}, {3, 9}};
    CHECK_NEAR(path.length(), 10.0, 1e-12);

    ThreatField ring;
    ring.add_zone({{30.0, 20.0}, 14.0, 1.0, "ring"});
    Path through;
    through.points = {{0, 20}, {60, 20}};
    const auto metrics = tapp::evaluate(through, ring, 2.0);
    CHECK_NEAR(metrics.length, 60.0, 1e-9);
    CHECK_NEAR(metrics.exposure, 14.0, 0.02);
    CHECK_NEAR(metrics.peak, 1.0, 1e-3);
    CHECK_NEAR(metrics.cost, 60.0 + 2.0 * metrics.exposure, 1e-9);
}

TEST_CASE(metrics_gain_helpers) {
    tapp::PathMetrics good;
    good.length = 80.0;
    good.exposure = 5.0;
    tapp::PathMetrics bad;
    bad.length = 100.0;
    bad.exposure = 10.0;
    CHECK_NEAR(good.length_gain_vs(bad), 0.2, 1e-12);
    CHECK_NEAR(good.exposure_gain_vs(bad), 0.5, 1e-12);
    CHECK_NEAR(bad.length_gain_vs(good), -0.25, 1e-12);
}

TEST_CASE(smoothing_shortcut_jagged_path) {
    const ThreatField field;
    const GridMap map(50, 50, 1.0, {0.0, 0.0});

    Path raw;
    raw.points = {{0, 5}, {10, 5.4}, {20, 5}, {30, 5.4}, {40, 5}, {45, 5}};
    const Path smoothed = tapp::smooth_path(raw, map, field, 1.0);

    CHECK(smoothed.points.size() < raw.points.size());
    CHECK(smoothed.length() <= raw.length() + 1e-9);
    CHECK(smoothed.points.front() == raw.points.front());
    CHECK(smoothed.points.back() == raw.points.back());
    CHECK(all_segments_clear(smoothed, map));
    CHECK_NEAR(smoothed.length(), 45.0, 1e-6);
}

TEST_CASE(smoothing_respects_no_fly) {
    const ThreatField field = wall_field();
    const GridMap map = GridMap::from_field(field, 60, 40, 1.0);

    Path raw;
    raw.points = {{5, 20}, {20, 20}, {25, 20}, {25, 34}, {35, 34}, {35, 20}, {40, 20}, {55, 20}};
    const Path smoothed = tapp::smooth_path(raw, map, field, 0.0);

    CHECK(all_segments_clear(smoothed, map));
    CHECK(smoothed.points.front() == raw.points.front());
    CHECK(smoothed.points.back() == raw.points.back());
    CHECK(smoothed.length() <= raw.length() + 1e-9);
    // It may cut the corner, but never through the wall band.
    for (const Vec2& p : smoothed.points) {
        CHECK(!(p.x > 28.0 && p.x < 32.0 && p.y < 26.0));
    }
}

TEST_CASE(smoothing_does_not_cut_through_threat_ring) {
    ThreatField field;
    field.add_zone({{30.0, 20.0}, 14.0, 1.0, "ring"});
    const GridMap map(70, 60, 1.0, {0.0, 0.0});

    Path raw;
    raw.points = {{0, 20}, {15, 20}, {20, 36}, {40, 36}, {45, 20}, {60, 20}};
    const auto before = tapp::evaluate(raw, field, 3.0);
    const Path smoothed = tapp::smooth_path(raw, map, field, 3.0);
    const auto after = tapp::evaluate(smoothed, field, 3.0);

    CHECK(after.cost <= before.cost + 1e-6);
    CHECK(after.exposure < 2.0);
    // The chord straight through the ring is cheaper in distance but not in
    // weighted cost, so a northern waypoint must survive.
    double max_y = 0.0;
    for (const Vec2& p : smoothed.points) {
        max_y = std::max(max_y, p.y);
    }
    CHECK(max_y > 30.0);
}

TEST_CASE(smoothing_keeps_short_paths_intact) {
    const ThreatField field;
    const GridMap map(20, 20, 1.0, {0.0, 0.0});
    Path two_points;
    two_points.points = {{1, 1}, {10, 10}};
    const Path result = tapp::smooth_path(two_points, map, field, 1.0);
    CHECK(result.points.size() == 2);
    CHECK(result.points[0] == Vec2(1, 1));
    CHECK(result.points[1] == Vec2(10, 10));
}
