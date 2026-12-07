#include "test_harness.hpp"

#include <limits>

#include "tapp/grid_map.hpp"

using tapp::GridMap;
using tapp::NoFlyZone;
using tapp::Polygon;
using tapp::ThreatField;
using tapp::Vec2;

namespace {

ThreatField field_with_wall() {
    ThreatField field;
    NoFlyZone wall;
    wall.name = "wall";
    wall.polygon = Polygon({{10, 0}, {14, 0}, {14, 30}, {10, 30}});
    field.add_no_fly(wall);
    return field;
}

ThreatField field_with_thin_wall() {
    ThreatField field;
    NoFlyZone wall;
    wall.name = "thin";
    // 0.2 m wide: narrower than a cell, so centre-only rasterization would miss
    // it. The edge-crossing test has to catch it.
    wall.polygon = Polygon({{10.0, 2.0}, {10.2, 2.0}, {10.2, 18.0}, {10.0, 18.0}});
    field.add_no_fly(wall);
    return field;
}

}  // namespace

TEST_CASE(grid_basics) {
    const GridMap map(40, 30, 2.0, {0.0, 0.0});
    CHECK(map.width() == 40);
    CHECK(map.height() == 30);
    CHECK(map.cell_count() == 1200);
    CHECK_NEAR(map.cell_size(), 2.0, 1e-12);
    CHECK_NEAR(map.cell_center(0, 0).x, 1.0, 1e-12);
    CHECK_NEAR(map.cell_center(3, 2).y, 5.0, 1e-12);
    CHECK(!map.blocked(0, 0));
    CHECK(map.blocked(-1, 0));
    CHECK(map.blocked(40, 0));
    CHECK(map.blocked_cells() == 0);
}

TEST_CASE(grid_cell_roundtrip) {
    const GridMap map(20, 10, 1.0, {0.0, 0.0});
    CHECK(map.to_cell({0.5, 0.5}) == std::make_pair(0, 0));
    CHECK(map.to_cell({12.5, 7.5}) == std::make_pair(12, 7));
    const auto [ix, iy] = map.to_cell({12.4, 6.6});
    CHECK(ix == 12);
    CHECK(iy == 6);
    CHECK_NEAR(map.cell_center(ix, iy).x, 12.5, 1e-12);
}

TEST_CASE(grid_rasterizes_polygon) {
    const GridMap map = GridMap::from_field(field_with_wall(), 60, 40, 1.0, {0.0, 0.0});
    CHECK(map.blocked_cells() >= 4 * 30);
    CHECK(map.blocked(12, 15));
    CHECK(!map.blocked(5, 15));
    CHECK(!map.blocked(20, 15));
}

TEST_CASE(grid_catches_thin_wall) {
    const GridMap map = GridMap::from_field(field_with_thin_wall(), 30, 20, 1.0, {0.0, 0.0});
    CHECK(map.blocked_cells() > 0);
    CHECK(!map.segment_clear({0, 10}, {29, 10}));
    CHECK(map.segment_clear({0, 10}, {8, 10}));
}

TEST_CASE(grid_segment_clear) {
    const GridMap map = GridMap::from_field(field_with_wall(), 60, 40, 1.0, {0.0, 0.0});
    CHECK(!map.segment_clear({0, 15}, {30, 15}));
    CHECK(map.segment_clear({0, 15}, {8, 15}));
    CHECK(map.segment_clear({0, 35}, {59, 35}));
    CHECK(!map.segment_clear({-5, 15}, {5, 15}));  // outside the map counts blocked
}

TEST_CASE(grid_clamp) {
    const GridMap map(10, 10, 1.0, {0.0, 0.0});
    const Vec2 clamped = map.clamp_to_bounds({-3.0, 12.0});
    CHECK_NEAR(clamped.x, 0.0, 1e-12);
    CHECK_NEAR(clamped.y, 10.0, 1e-12);
}

TEST_CASE(grid_handles_non_finite_and_invalid_cell_size) {
    const GridMap map = GridMap::from_field(field_with_wall(), 20, 20, 0.0, {0.0, 0.0});
    CHECK_NEAR(map.cell_size(), 1.0, 1e-12);
    CHECK(map.blocked(12, 15));

    const double nan = std::numeric_limits<double>::quiet_NaN();
    const double inf = std::numeric_limits<double>::infinity();
    CHECK(map.blocked_at({nan, 5.0}));
    CHECK(map.blocked_at({inf, 5.0}));
    CHECK(map.blocked_at({1e15, 5.0}));
}
