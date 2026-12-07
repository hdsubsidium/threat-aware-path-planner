// Text scenario files: grid setup, start/goal, threat rings and no-fly polygons.
#pragma once

#include <string>

#include "tapp/threat.hpp"

namespace tapp {

struct Scenario {
    std::string name;
    int width = 0;          // grid cells
    int height = 0;         // grid cells
    double cell_size = 1.0; // metres per cell
    Vec2 start;
    Vec2 goal;
    double threat_weight = 4.0;
    int rrt_iterations = 4000;
    ThreatField field;

    double world_width() const { return width * cell_size; }
    double world_height() const { return height * cell_size; }
};

// Parses one scenario file. Throws std::runtime_error with a "line N: ..."
// message on malformed input or missing mandatory entries.
Scenario load_scenario(const std::string& path);

// Same parser over already-loaded text, used by tests.
Scenario parse_scenario(const std::string& text, const std::string& name = "<memory>");

}  // namespace tapp
