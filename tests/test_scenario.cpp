#include "test_harness.hpp"

#include "tapp/scenario.hpp"

using tapp::Scenario;

namespace {

const char* kValid = R"(
# A small test scenario
size 100 60
cell 2.0
start 10 20
goal 180 100
weight 2.5
rrt 1500

threat 100 60 30 0.9
nofly box 120 40 140 40 140 80 120 80
)";

bool throws(const std::string& text) {
    try {
        (void)tapp::parse_scenario(text, "bad");
    } catch (const std::exception&) {
        return true;
    }
    return false;
}

std::string error_of(const std::string& text) {
    try {
        (void)tapp::parse_scenario(text, "bad");
    } catch (const std::exception& error) {
        return error.what();
    }
    return "";
}

bool contains(const std::string& haystack, const std::string& needle) {
    return haystack.find(needle) != std::string::npos;
}

}  // namespace

TEST_CASE(scenario_parses_all_fields) {
    const Scenario scenario = tapp::parse_scenario(kValid, "valid");

    CHECK(scenario.name == "valid");
    CHECK(scenario.width == 100);
    CHECK(scenario.height == 60);
    CHECK_NEAR(scenario.cell_size, 2.0, 1e-12);
    CHECK_NEAR(scenario.start.x, 10.0, 1e-12);
    CHECK_NEAR(scenario.goal.y, 100.0, 1e-12);
    CHECK_NEAR(scenario.threat_weight, 2.5, 1e-12);
    CHECK(scenario.rrt_iterations == 1500);
    REQUIRE(scenario.field.zones().size() == 1);
    CHECK_NEAR(scenario.field.zones()[0].radius, 30.0, 1e-12);
    REQUIRE(scenario.field.no_fly_zones().size() == 1);
    CHECK(scenario.field.no_fly_zones()[0].name == "box");
    CHECK(scenario.field.no_fly_zones()[0].polygon.vertices().size() == 4);
    CHECK_NEAR(scenario.world_width(), 200.0, 1e-12);
}

TEST_CASE(scenario_inline_comments_and_defaults) {
    const Scenario scenario = tapp::parse_scenario(
        "size 40 40\n"
        "start 2 2 # lower left\n"
        "goal 18 18\n"
        "cell 0.5\n",
        "defaults");
    CHECK_NEAR(scenario.threat_weight, 4.0, 1e-12);  // default weight
    CHECK(scenario.rrt_iterations == 4000);
    CHECK(scenario.field.zones().empty());
}

TEST_CASE(scenario_rejects_bad_input) {
    CHECK(throws("start 1 1\ngoal 5 5\n"));                    // missing size
    CHECK(throws("size 10 10\ngoal 5 5\n"));                    // missing start
    CHECK(throws("size 10 10\nstart 1 1\n"));                   // missing goal
    CHECK(throws("size 0 10\nstart 1 1\ngoal 5 5\n"));          // zero size
    CHECK(throws("size 10 10\nstart 1 1\ngoal 5 5\nbanana 3\n"));  // unknown directive
    CHECK(throws("size 10 10\nstart 1 1\ngoal 5 5\ncell -1\n"));
    CHECK(throws("size 10 10\nstart 1 1\ngoal 5 5\nthreat 5 5 0 1\n"));
    CHECK(throws("size 10 10\nstart 1 1\ngoal 5 5\nnofly x 1 1 2 2\n"));  // too few points
    CHECK(throws("size 10 10\nstart 1 1\ngoal 5 5\nthreat 1 2 3\n"));
    CHECK(throws("size 10 10\nstart 1 1\ngoal 5 5\nweight abc\n"));
}

TEST_CASE(scenario_rejects_fractional_grid_dimensions) {
    // A fractional width used to be truncated to 10 cells without a word.
    const std::string width_error =
        error_of("size 10.5 10\nstart 1 1\ngoal 5 5\n");
    CHECK(contains(width_error, "line 1:"));
    CHECK(contains(width_error, "whole"));

    const std::string height_error =
        error_of("size 10 10\ncell 1\nstart 1 1\ngoal 5 5\nsize 10 10.25\n");
    CHECK(contains(height_error, "line 5:"));
    CHECK(contains(height_error, "whole"));

    CHECK(throws("size 10 10.5\nstart 1 1\ngoal 5 5\n"));
    CHECK(!throws("size 10.0 10\nstart 1 1\ngoal 5 5\n"));  // fine: 10.0 is integral
}

TEST_CASE(scenario_rejects_fractional_rrt_iterations) {
    // 1500.5 iterations used to be truncated to 1500.
    const std::string error =
        error_of("size 10 10\nstart 1 1\ngoal 5 5\nrrt 1500.5\n");
    CHECK(contains(error, "line 4:"));
    CHECK(contains(error, "whole"));
    CHECK(throws("size 10 10\nstart 1 1\ngoal 5 5\nrrt 1500.9\n"));
}

TEST_CASE(scenario_rejects_geometry_outside_grid) {
    CHECK(throws("size 10 10\nstart -1 1\ngoal 5 5\n"));
    CHECK(throws("size 10 10\nstart 1 1\ngoal 11 5\n"));
    // Start inside the polygon, stated after the polygon.
    CHECK(throws("size 10 10\nstart 2 2\ngoal 8 8\nnofly box 0 0 4 0 4 4 0 4\n"));
    // Goal inside the polygon.
    CHECK(throws("size 10 10\nstart 1 1\ngoal 2 2\nnofly box 0 0 4 0 4 4 0 4\n"));
}

TEST_CASE(scenario_rejects_non_finite_numbers) {
    CHECK(throws("size 10 10\nstart 1 1\ngoal 5 5\nweight inf\n"));
    CHECK(throws("size 10 10\nstart 1 1\ngoal 5 5\nweight nan\n"));
    CHECK(throws("size 10 10\nstart 1 1\ngoal 5 5\ncell inf\n"));
    CHECK(throws("size 10 10\nstart 1 1\ngoal 5 5\nthreat 5 5 inf 1\n"));
}
