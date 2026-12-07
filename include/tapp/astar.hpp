// Threat-weighted A* on the occupancy grid.
#pragma once

#include <cstddef>
#include <vector>

#include "tapp/grid_map.hpp"
#include "tapp/path.hpp"
#include "tapp/threat.hpp"

namespace tapp {

struct PlannerOptions {
    double threat_weight = 4.0;   // multiplier on exposure in the edge cost
    double heuristic_weight = 1.0;  // >1 gives weighted A*, faster but suboptimal
    bool allow_diagonal = true;
};

struct AStarResult {
    Path path;
    bool success = false;
    std::size_t expanded_nodes = 0;
    double elapsed_ms = 0.0;
};

// Eight-connected A*. Edge cost is Euclidean length times the locally averaged
// threat multiplier, so the heuristic (octile distance) stays admissible for
// heuristic_weight == 1.
AStarResult plan_astar(const GridMap& map, const ThreatField& field, Vec2 start, Vec2 goal,
                       const PlannerOptions& options = {});

}  // namespace tapp
