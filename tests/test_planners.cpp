#include "test_harness.hpp"

#include <vector>

#include "tapp/astar.hpp"
#include "tapp/rrtstar.hpp"

using tapp::AStarResult;
using tapp::GridMap;
using tapp::NoFlyZone;
using tapp::Path;
using tapp::PlannerOptions;
using tapp::Polygon;
using tapp::RrtOptions;
using tapp::RrtResult;
using tapp::ThreatField;
using tapp::ThreatZone;
using tapp::Vec2;

namespace {

ThreatField wall_field(double top) {
    ThreatField field;
    NoFlyZone wall;
    wall.name = "wall";
    wall.polygon = Polygon({{28, 0}, {32, 0}, {32, top}, {28, top}});
    field.add_no_fly(wall);
    return field;
}

ThreatField ring_field() {
    ThreatField field;
    field.add_zone({{30.0, 20.0}, 14.0, 1.0, "ring"});
    return field;
}

bool path_is_free(const Path& path, const GridMap& map) {
    if (path.points.size() < 2) {
        return false;
    }
    for (std::size_t i = 1; i < path.points.size(); ++i) {
        if (!map.segment_clear(path.points[i - 1], path.points[i])) {
            return false;
        }
    }
    return true;
}

bool crosses_band(const Path& path, double x0, double x1, double min_y) {
    for (std::size_t i = 1; i < path.points.size(); ++i) {
        const Vec2 a = path.points[i - 1];
        const Vec2 b = path.points[i];
        for (int k = 0; k <= 100; ++k) {
            const Vec2 p = tapp::lerp(a, b, k / 100.0);
            if (p.x >= x0 && p.x <= x1 && p.y < min_y) {
                return true;
            }
        }
    }
    return false;
}

}  // namespace

TEST_CASE(astar_straight_line) {
    const ThreatField field;
    const GridMap map(100, 24, 1.0, {0.0, 0.0});
    const AStarResult result = tapp::plan_astar(map, field, {5, 12}, {95, 12});

    REQUIRE(result.success);
    CHECK_NEAR(result.path.length(), 90.0, 1.5);
    CHECK_NEAR(tapp::evaluate(result.path, field, 0.0).exposure, 0.0, 1e-12);
    CHECK(result.path.points.front() == Vec2(5, 12));
    CHECK(result.path.points.back() == Vec2(95, 12));
    CHECK(result.expanded_nodes > 0);
    CHECK(path_is_free(result.path, map));
}

TEST_CASE(astar_detours_around_wall) {
    const ThreatField field = wall_field(26.0);
    const GridMap map = GridMap::from_field(field, 60, 40, 1.0);
    const AStarResult result = tapp::plan_astar(map, field, {5, 20}, {55, 20});

    REQUIRE(result.success);
    CHECK(result.path.length() > 52.0);  // straight line would be 50 m
    CHECK(path_is_free(result.path, map));
    // The wall reaches y = 26, so the only way past is above it.
    CHECK(!crosses_band(result.path, 28.0, 32.0, 26.0));
}

TEST_CASE(astar_threat_weight_changes_route) {
    const ThreatField field = ring_field();
    const GridMap map(60, 40, 1.0, {0.0, 0.0});

    PlannerOptions cheap;
    cheap.threat_weight = 0.0;
    const AStarResult direct = tapp::plan_astar(map, field, {5, 20}, {55, 20}, cheap);

    PlannerOptions cautious;
    cautious.threat_weight = 10.0;
    const AStarResult detour = tapp::plan_astar(map, field, {5, 20}, {55, 20}, cautious);

    REQUIRE(direct.success);
    REQUIRE(detour.success);

    const auto direct_metrics = tapp::evaluate(direct.path, field, 0.0);
    const auto detour_metrics = tapp::evaluate(detour.path, field, 0.0);

    CHECK(direct_metrics.exposure > 5.0);       // walks through the ring
    CHECK(detour_metrics.exposure < 0.5);       // steers clear of it
    CHECK(detour.path.length() > direct.path.length() + 5.0);
    CHECK(direct_metrics.peak > 0.9);
    CHECK(detour_metrics.peak < 0.2);
}

TEST_CASE(astar_fails_when_goal_is_walled_off) {
    ThreatField field;
    NoFlyZone wall;
    wall.polygon = Polygon({{28, 0}, {32, 0}, {32, 40}, {28, 40}});
    field.add_no_fly(wall);
    const GridMap map = GridMap::from_field(field, 60, 40, 1.0);

    const AStarResult result = tapp::plan_astar(map, field, {5, 20}, {55, 20});
    CHECK(!result.success);
    CHECK(result.path.points.empty());
}

TEST_CASE(astar_rejects_blocked_start) {
    ThreatField field;
    NoFlyZone block;
    block.polygon = Polygon({{0, 0}, {10, 0}, {10, 10}, {0, 10}});
    field.add_no_fly(block);
    const GridMap map = GridMap::from_field(field, 40, 40, 1.0);
    const AStarResult result = tapp::plan_astar(map, field, {5, 5}, {30, 30});
    CHECK(!result.success);
}

TEST_CASE(rrt_star_straight_line) {
    const ThreatField field;
    const GridMap map(80, 40, 1.0, {0.0, 0.0});

    RrtOptions options;
    options.max_iterations = 4000;
    options.step_size = 2.0;
    options.seed = 7;

    const RrtResult result = tapp::plan_rrt_star(map, field, {6, 20}, {74, 20}, options);

    REQUIRE(result.success);
    CHECK(result.path.points.front() == Vec2(6, 20));
    CHECK(result.path.points.back() == Vec2(74, 20));
    CHECK(result.nodes > 100);
    CHECK(result.path.length() < 75.0);
    CHECK(path_is_free(result.path, map));
}

TEST_CASE(rrt_star_is_deterministic) {
    const ThreatField field = wall_field(26.0);
    const GridMap map = GridMap::from_field(field, 60, 40, 1.0);

    RrtOptions options;
    options.max_iterations = 3000;
    options.step_size = 2.0;
    options.seed = 12345;

    const RrtResult first = tapp::plan_rrt_star(map, field, {5, 20}, {55, 20}, options);
    const RrtResult second = tapp::plan_rrt_star(map, field, {5, 20}, {55, 20}, options);

    REQUIRE(first.success);
    REQUIRE(second.success);
    REQUIRE(first.path.points.size() == second.path.points.size());
    for (std::size_t i = 0; i < first.path.points.size(); ++i) {
        CHECK(first.path.points[i] == second.path.points[i]);
    }
    CHECK(first.nodes == second.nodes);
}

TEST_CASE(rrt_star_rounds_wall) {
    const ThreatField field = wall_field(26.0);
    const GridMap map = GridMap::from_field(field, 60, 40, 1.0);

    RrtOptions options;
    options.max_iterations = 8000;
    options.step_size = 2.0;
    options.rewire_radius = 6.0;
    options.seed = 99;

    const RrtResult result = tapp::plan_rrt_star(map, field, {5, 20}, {55, 20}, options);

    REQUIRE(result.success);
    CHECK(path_is_free(result.path, map));
    CHECK(!crosses_band(result.path, 28.0, 32.0, 26.0));
}

TEST_CASE(rrt_star_fails_when_walled_off) {
    ThreatField field;
    NoFlyZone wall;
    wall.polygon = Polygon({{28, 0}, {32, 0}, {32, 40}, {28, 40}});
    field.add_no_fly(wall);
    const GridMap map = GridMap::from_field(field, 60, 40, 1.0);

    RrtOptions options;
    options.max_iterations = 1500;
    options.seed = 3;

    const RrtResult result = tapp::plan_rrt_star(map, field, {5, 20}, {55, 20}, options);
    CHECK(!result.success);
}

TEST_CASE(rrt_star_uses_threat_cost) {
    const ThreatField field = ring_field();
    const GridMap map(60, 40, 1.0, {0.0, 0.0});

    RrtOptions cheap;
    cheap.max_iterations = 6000;
    cheap.threat_weight = 0.0;
    cheap.seed = 11;
    const RrtResult direct = tapp::plan_rrt_star(map, field, {5, 20}, {55, 20}, cheap);

    RrtOptions cautious;
    cautious.max_iterations = 6000;
    cautious.threat_weight = 10.0;
    cautious.seed = 11;
    const RrtResult safe = tapp::plan_rrt_star(map, field, {5, 20}, {55, 20}, cautious);

    REQUIRE(direct.success);
    REQUIRE(safe.success);
    CHECK(tapp::evaluate(direct.path, field, 0.0).exposure >
          tapp::evaluate(safe.path, field, 0.0).exposure + 1.0);
}

TEST_CASE(rrt_star_rejects_invalid_options) {
    const ThreatField field;
    const GridMap map(40, 40, 1.0, {0.0, 0.0});

    RrtOptions bad_step;
    bad_step.step_size = -1.0;
    CHECK(!tapp::plan_rrt_star(map, field, {5, 5}, {35, 35}, bad_step).success);

    RrtOptions bad_weight;
    bad_weight.threat_weight = -2.0;
    CHECK(!tapp::plan_rrt_star(map, field, {5, 5}, {35, 35}, bad_weight).success);
}
