#include "test_harness.hpp"

#include <string>

#include "tapp/svg.hpp"

using tapp::GridMap;
using tapp::NoFlyZone;
using tapp::Path;
using tapp::PathLayer;
using tapp::Polygon;
using tapp::SvgOptions;
using tapp::ThreatField;
using tapp::ThreatZone;

namespace {

bool contains(const std::string& haystack, const std::string& needle) {
    return haystack.find(needle) != std::string::npos;
}

}  // namespace

TEST_CASE(svg_renders_map_and_layers) {
    ThreatField field;
    field.add_zone({{20.0, 20.0}, 8.0, 0.8, "ring"});
    NoFlyZone block;
    block.name = "block";
    block.polygon = Polygon({{30, 10}, {40, 10}, {40, 20}, {30, 20}});
    field.add_no_fly(block);

    const GridMap map = GridMap::from_field(field, 50, 40, 1.0);

    Path a;
    a.points = {{2, 2}, {20, 10}, {45, 35}};
    Path b;
    b.points = {{2, 2}, {25, 25}, {45, 35}};

    SvgOptions options;
    options.title = "Test & <map>";
    options.subtitle = "two paths";

    const std::string svg = tapp::render_svg(
        map, field, {{"A*", a, "#b2182b", 2.5, false}, {"RRT*", b, "#2166ac", 1.5, true}},
        options);

    CHECK(contains(svg, "<svg"));
    CHECK(contains(svg, "</svg>"));
    CHECK(contains(svg, "polyline"));
    CHECK(contains(svg, "radialGradient"));
    CHECK(contains(svg, "polygon"));
    CHECK(contains(svg, "block"));
    CHECK(contains(svg, "Test &amp; &lt;map&gt;"));
    CHECK(contains(svg, "stroke-dasharray"));
    CHECK(contains(svg, ">G<"));
    CHECK(contains(svg, ">S<"));
    CHECK(contains(svg, "10 m"));  // scale bar
}

TEST_CASE(svg_weight_formats_the_actual_value) {
    // The subtitle used to print int(w * 10) / 10, so 0.5 came out as "0".
    CHECK(tapp::format_weight(0.5) == "0.5");
    CHECK(tapp::format_weight(0.05) == "0.05");
    CHECK(tapp::format_weight(1.25) == "1.25");
    CHECK(tapp::format_weight(4.0) == "4");
    CHECK(tapp::format_weight(2.0) == "2");

    SvgOptions options;
    options.subtitle = "threat weight " + tapp::format_weight(0.5);
    ThreatField field;
    field.add_zone({{10.0, 10.0}, 5.0, 1.0, "z"});
    const GridMap map = GridMap::from_field(field, 20, 20, 1.0);
    const std::string svg = tapp::render_svg(map, field, {}, options);
    CHECK(contains(svg, "threat weight 0.5"));
}

TEST_CASE(svg_handles_empty_map) {
    const ThreatField field;
    const GridMap empty;
    const std::string svg = tapp::render_svg(empty, field, {}, SvgOptions{});
    CHECK(contains(svg, "empty map"));
    CHECK(contains(svg, "</svg>"));
}

TEST_CASE(svg_escapes_labels) {
    ThreatField field;
    field.add_zone({{10.0, 10.0}, 5.0, 1.0, "z"});
    const GridMap map = GridMap::from_field(field, 20, 20, 1.0);

    SvgOptions options;
    options.title = "quote\" and apostrophe'";
    const std::string svg = tapp::render_svg(map, field, {}, options);
    CHECK(contains(svg, "&quot;"));
    CHECK(contains(svg, "&apos;"));
}

TEST_CASE(svg_respects_nonzero_map_origin) {
    ThreatField origin_zero_field;
    origin_zero_field.add_zone({{10.0, 10.0}, 4.0, 0.8, "z"});
    const GridMap zero_map = GridMap::from_field(origin_zero_field, 20, 20, 1.0, {0.0, 0.0});

    ThreatField shifted_field;
    shifted_field.add_zone({{110.0, 60.0}, 4.0, 0.8, "z"});
    const GridMap shifted_map = GridMap::from_field(shifted_field, 20, 20, 1.0, {100.0, 50.0});

    SvgOptions options;
    options.title = "Origin";
    const std::string svg_zero = tapp::render_svg(zero_map, origin_zero_field, {}, options);
    const std::string svg_shifted = tapp::render_svg(shifted_map, shifted_field, {}, options);

    const std::size_t pos_zero = svg_zero.find("<circle cx=\"");
    const std::size_t pos_shifted = svg_shifted.find("<circle cx=\"");
    REQUIRE(pos_zero != std::string::npos);
    REQUIRE(pos_shifted != std::string::npos);
    const std::size_t end_zero = svg_zero.find('\n', pos_zero);
    const std::size_t end_shifted = svg_shifted.find('\n', pos_shifted);
    CHECK(svg_zero.substr(pos_zero, end_zero - pos_zero) ==
          svg_shifted.substr(pos_shifted, end_shifted - pos_shifted));
    CHECK(contains(svg_shifted, ">100<"));
    CHECK(contains(svg_shifted, ">50<"));
}
