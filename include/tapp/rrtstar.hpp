// RRT* sampling-based planner used as an alternative to grid A*.
#pragma once

#include <cstddef>
#include <cstdint>

#include "tapp/grid_map.hpp"
#include "tapp/path.hpp"
#include "tapp/threat.hpp"

namespace tapp {

struct RrtOptions {
    int max_iterations = 4000;
    double step_size = 2.0;        // metres per extension
    double goal_bias = 0.05;       // probability of sampling the goal directly
    double goal_connect_radius = 2.5;
    double rewire_radius = 7.0;
    double threat_weight = 4.0;
    std::uint64_t seed = 0x5EED1234ULL;
};

struct RrtResult {
    Path path;
    bool success = false;
    std::size_t nodes = 0;
    double elapsed_ms = 0.0;
};

// RRT* with best-parent selection and local rewiring. Sampling is uniform over
// the map bounds; edges are accepted only when the occupancy grid reports the
// segment clear. Deterministic for a fixed seed.
RrtResult plan_rrt_star(const GridMap& map, const ThreatField& field, Vec2 start, Vec2 goal,
                        const RrtOptions& options = {});

}  // namespace tapp
