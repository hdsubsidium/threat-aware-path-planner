#include "tapp/scenario.hpp"

#include <cctype>
#include <cmath>
#include <cstdint>
#include <fstream>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

namespace tapp {
namespace {

[[noreturn]] void fail(int line, const std::string& message) {
    throw std::runtime_error("line " + std::to_string(line) + ": " + message);
}

std::vector<double> read_numbers(std::istringstream& stream, int line) {
    std::vector<double> values;
    double value = 0.0;
    while (stream >> value) {
        if (!std::isfinite(value)) {
            fail(line, "expected a finite numeric value");
        }
        values.push_back(value);
    }
    if (!stream.eof()) {
        fail(line, "expected a numeric value");
    }
    return values;
}

double expect_one(const std::vector<double>& values, int line, const char* what) {
    if (values.size() != 1) {
        fail(line, std::string(what) + " expects exactly one number");
    }
    return values.front();
}

Vec2 expect_point(const std::vector<double>& values, int line, const char* what) {
    if (values.size() != 2) {
        fail(line, std::string(what) + " expects two coordinates (x y)");
    }
    return {values[0], values[1]};
}

}  // namespace

Scenario parse_scenario(const std::string& text, const std::string& name) {
    Scenario scenario;
    scenario.name = name;

    bool have_size = false;
    bool have_start = false;
    bool have_goal = false;

    std::istringstream lines(text);
    std::string raw;
    int line_no = 0;

    while (std::getline(lines, raw)) {
        ++line_no;
        const std::size_t comment = raw.find('#');
        if (comment != std::string::npos) {
            raw.erase(comment);
        }
        std::istringstream tokens(raw);
        std::string directive;
        if (!(tokens >> directive)) {
            continue;  // blank line
        }

        if (directive == "size") {
            std::vector<double> values = read_numbers(tokens, line_no);
            if (values.size() != 2) {
                fail(line_no, "size expects width and height in cells");
            }
            for (std::size_t axis = 0; axis < 2; ++axis) {
                const char* what = axis == 0 ? "grid width" : "grid height";
                if (std::floor(values[axis]) != values[axis]) {
                    std::ostringstream message;
                    message << what << " must be a whole number of cells, got " << values[axis];
                    fail(line_no, message.str());
                }
                if (values[axis] <= 0 || values[axis] > 4000) {
                    fail(line_no, "grid dimensions must be in 1..4000");
                }
            }
            scenario.width = static_cast<int>(values[0]);
            scenario.height = static_cast<int>(values[1]);
            if (static_cast<std::int64_t>(scenario.width) * scenario.height > 4000000LL) {
                fail(line_no, "grid is larger than 4,000,000 cells");
            }
            have_size = true;
        } else if (directive == "cell") {
            const double value = expect_one(read_numbers(tokens, line_no), line_no, "cell");
            if (value <= 0.0) {
                fail(line_no, "cell size must be positive");
            }
            scenario.cell_size = value;
        } else if (directive == "start") {
            scenario.start = expect_point(read_numbers(tokens, line_no), line_no, "start");
            have_start = true;
        } else if (directive == "goal") {
            scenario.goal = expect_point(read_numbers(tokens, line_no), line_no, "goal");
            have_goal = true;
        } else if (directive == "weight") {
            const double value = expect_one(read_numbers(tokens, line_no), line_no, "weight");
            if (value < 0.0) {
                fail(line_no, "threat weight must be non-negative");
            }
            scenario.threat_weight = value;
        } else if (directive == "rrt") {
            const double value = expect_one(read_numbers(tokens, line_no), line_no, "rrt");
            if (std::floor(value) != value) {
                std::ostringstream message;
                message << "rrt iterations must be a whole number, got " << value;
                fail(line_no, message.str());
            }
            if (value < 100 || value > 200000) {
                fail(line_no, "rrt iterations must be in 100..200000");
            }
            scenario.rrt_iterations = static_cast<int>(value);
        } else if (directive == "threat") {
            std::vector<double> values = read_numbers(tokens, line_no);
            if (values.size() != 4) {
                fail(line_no, "threat expects 'x y radius peak'");
            }
            if (values[2] <= 0.0) {
                fail(line_no, "threat radius must be positive");
            }
            if (values[3] < 0.0) {
                fail(line_no, "threat peak must be non-negative");
            }
            ThreatZone zone;
            zone.center = {values[0], values[1]};
            zone.radius = values[2];
            zone.peak = values[3];
            scenario.field.add_zone(zone);
        } else if (directive == "nofly") {
            std::string zone_name;
            if (!(tokens >> zone_name)) {
                fail(line_no, "nofly expects a name followed by x y pairs");
            }
            std::vector<double> values = read_numbers(tokens, line_no);
            if (values.size() < 6 || values.size() % 2 != 0) {
                fail(line_no, "nofly needs at least three x y pairs");
            }
            NoFlyZone zone;
            zone.name = zone_name;
            for (std::size_t i = 0; i + 1 < values.size(); i += 2) {
                zone.polygon.add({values[i], values[i + 1]});
            }
            scenario.field.add_no_fly(zone);
        } else {
            fail(line_no, "unknown directive '" + directive + "'");
        }
    }

    if (!have_size) {
        throw std::runtime_error(name + ": missing 'size' directive");
    }
    if (!have_start || !have_goal) {
        throw std::runtime_error(name + ": both 'start' and 'goal' are required");
    }

    const double world_w = scenario.world_width();
    const double world_h = scenario.world_height();
    auto inside = [&](Vec2 p) {
        return p.x >= 0.0 && p.y >= 0.0 && p.x < world_w && p.y < world_h;
    };
    if (!inside(scenario.start)) {
        throw std::runtime_error(name + ": start lies outside the grid");
    }
    if (!inside(scenario.goal)) {
        throw std::runtime_error(name + ": goal lies outside the grid");
    }
    if (scenario.field.blocked(scenario.start)) {
        throw std::runtime_error(name + ": start lies inside a no-fly polygon");
    }
    if (scenario.field.blocked(scenario.goal)) {
        throw std::runtime_error(name + ": goal lies inside a no-fly polygon");
    }

    return scenario;
}

Scenario load_scenario(const std::string& path) {
    std::ifstream file(path);
    if (!file) {
        throw std::runtime_error("cannot open scenario file: " + path);
    }
    std::ostringstream buffer;
    buffer << file.rdbuf();

    std::string name = path;
    const std::size_t slash = name.find_last_of("/\\");
    if (slash != std::string::npos) {
        name = name.substr(slash + 1);
    }
    const std::size_t dot = name.find_last_of('.');
    if (dot != std::string::npos) {
        name = name.substr(0, dot);
    }
    return parse_scenario(buffer.str(), name);
}

}  // namespace tapp
