#include "test_harness.hpp"

#include "tapp/geometry.hpp"

using tapp::Polygon;
using tapp::Vec2;

TEST_CASE(vec2_arithmetic) {
    const Vec2 a{3.0, 4.0};
    const Vec2 b{1.0, 2.0};
    CHECK_NEAR(tapp::norm(a), 5.0, 1e-12);
    CHECK_NEAR(tapp::dot(a, b), 11.0, 1e-12);
    CHECK_NEAR(tapp::cross(a, b), 2.0, 1e-12);
    CHECK((a + b) == Vec2(4.0, 6.0));
    CHECK((a - b) == Vec2(2.0, 2.0));
    CHECK((b * 2.0) == Vec2(2.0, 4.0));
    CHECK_NEAR(tapp::distance(a, b), std::sqrt(8.0), 1e-12);
    CHECK((tapp::normalized(Vec2{0.0, 0.0}) == Vec2{}));
    CHECK_NEAR(tapp::norm(tapp::normalized(a)), 1.0, 1e-12);
}

TEST_CASE(point_to_segment_distance) {
    const Vec2 a{0.0, 0.0};
    const Vec2 b{10.0, 0.0};
    CHECK_NEAR(tapp::point_segment_distance(Vec2{5.0, 3.0}, a, b), 3.0, 1e-12);
    // Closest point is the endpoint, not the infinite line.
    CHECK_NEAR(tapp::point_segment_distance(Vec2{-4.0, 3.0}, a, b), 5.0, 1e-12);
    CHECK_NEAR(tapp::point_segment_distance(Vec2{13.0, 4.0}, a, b), 5.0, 1e-12);
    CHECK(tapp::closest_point_on_segment(Vec2{2.0, 0.5}, a, b) == Vec2(2.0, 0.0));
}

TEST_CASE(segment_intersections) {
    CHECK(tapp::segments_intersect({0, 0}, {10, 10}, {0, 10}, {10, 0}));
    CHECK(!tapp::segments_intersect({0, 0}, {4, 0}, {5, 0}, {9, 0}));
    CHECK(tapp::segments_intersect({0, 0}, {4, 0}, {4, 0}, {8, 0}));      // shared endpoint
    CHECK(tapp::segments_intersect({0, 0}, {10, 0}, {5, 0}, {5, 5}));     // T junction
    CHECK(tapp::segments_intersect({0, 0}, {10, 0}, {5, 0}, {6, 0}));     // collinear overlap
    CHECK(!tapp::segments_intersect({0, 0}, {10, 0}, {0, 1}, {10, 1}));   // parallel
}

TEST_CASE(polygon_containment) {
    Polygon square({{0, 0}, {10, 0}, {10, 10}, {0, 10}});
    CHECK(square.valid());
    CHECK(square.contains({5, 5}));
    CHECK(square.contains({0.5, 9.5}));
    CHECK(!square.contains({-1, 5}));
    CHECK(!square.contains({11, 5}));
    CHECK(!square.contains({5, -0.5}));
    CHECK_NEAR(square.area(), 100.0, 1e-9);
}

TEST_CASE(concave_polygon_containment) {
    // U shape open at the top: the notch must not be reported as inside.
    Polygon u({{0, 0}, {10, 0}, {10, 10}, {7, 10}, {7, 4}, {3, 4}, {3, 10}, {0, 10}});
    CHECK(u.contains({1, 8}));
    CHECK(u.contains({5, 2}));
    CHECK(!u.contains({5, 7}));
    CHECK_NEAR(u.area(), 76.0, 1e-9);
}

TEST_CASE(polygon_touches_segment) {
    Polygon square({{10, 10}, {30, 10}, {30, 30}, {10, 30}});
    CHECK(square.touches_segment({0, 20}, {40, 20}));
    CHECK(!square.touches_segment({0, 0}, {5, 5}));
    CHECK(!square.touches_segment({0, 5}, {40, 5}));
    CHECK(square.touches_segment({20, 20}, {25, 25}));  // fully inside
}
