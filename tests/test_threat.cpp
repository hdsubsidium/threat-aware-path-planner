#include "test_harness.hpp"

#include "tapp/threat.hpp"

using tapp::NoFlyZone;
using tapp::Polygon;
using tapp::ThreatField;
using tapp::ThreatZone;
using tapp::Vec2;

namespace {

ThreatField single_ring() {
    ThreatField field;
    field.add_zone({{30.0, 20.0}, 10.0, 1.0, "ring"});
    return field;
}

ThreatField wall_field() {
    ThreatField field;
    NoFlyZone wall;
    wall.name = "wall";
    wall.polygon = Polygon({{10, 0}, {14, 0}, {14, 30}, {10, 30}});
    field.add_no_fly(wall);
    return field;
}

}  // namespace

TEST_CASE(threat_falloff) {
    const ThreatZone zone{{0, 0}, 10.0, 2.0, "z"};
    CHECK_NEAR(zone.intensity_at({0, 0}), 2.0, 1e-12);
    CHECK_NEAR(zone.intensity_at({10, 0}), 0.0, 1e-12);
    CHECK_NEAR(zone.intensity_at({20, 0}), 0.0, 1e-12);
    CHECK_NEAR(zone.intensity_at({5, 0}), 1.0, 1e-12);  // cosine window at r = 0.5
    CHECK_NEAR(zone.intensity_at({0, -5}), zone.intensity_at({5, 0}), 1e-12);

    // Monotonically decreasing with distance.
    double previous = zone.intensity_at({0, 0});
    for (int i = 1; i <= 20; ++i) {
        const double value = zone.intensity_at({0.5 * i, 0});
        CHECK(value <= previous + 1e-12);
        previous = value;
    }
}

TEST_CASE(threat_fields_are_additive) {
    ThreatField field = single_ring();
    field.add_zone({{40.0, 20.0}, 10.0, 0.5, "second"});
    CHECK_NEAR(field.intensity({30, 20}), 1.0, 1e-12);
    CHECK_NEAR(field.intensity({40, 20}), 0.5, 1e-12);
    // Point 20 m from the first centre and 10 m from the second: only the first
    // contributes.
    CHECK_NEAR(field.intensity({50, 20}), 0.0, 1e-12);
}

TEST_CASE(threat_line_integral) {
    const ThreatField field = single_ring();
    // Along a diameter the cosine window integrates to peak * radius.
    const double through = field.line_integral({20, 20}, {40, 20}, 4000);
    CHECK_NEAR(through, 10.0, 1e-3);
    CHECK_NEAR(field.line_integral({0, 20}, {18, 20}, 4000), 0.0, 1e-12);
    CHECK_NEAR(field.peak_along({20, 20}, {40, 20}, 4000), 1.0, 1e-6);
    CHECK_NEAR(field.peak_along({0, 0}, {5, 0}, 100), 0.0, 1e-12);
}

TEST_CASE(no_fly_blocking_and_segments) {
    const ThreatField field = wall_field();
    CHECK(field.blocked({12, 15}));
    CHECK(!field.blocked({5, 15}));
    CHECK(!field.segment_clear({0, 15}, {30, 15}));
    CHECK(field.segment_clear({0, 15}, {8, 15}));
    CHECK(field.segment_clear({0, 40}, {30, 40}));

    // A segment running along the wall's top edge counts as blocked.
    CHECK(!field.segment_clear({0, 30}, {20, 30}));
}

TEST_CASE(no_fly_zone_named_polygon) {
    ThreatField field = wall_field();
    REQUIRE(field.no_fly_zones().size() == 1);
    CHECK(field.no_fly_zones().front().name == "wall");
    CHECK_NEAR(field.no_fly_zones().front().polygon.area(), 120.0, 1e-9);
}
