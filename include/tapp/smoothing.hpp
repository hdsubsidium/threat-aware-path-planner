// Post-processing: line-of-sight shortcutting under two guards.
#pragma once

#include "tapp/grid_map.hpp"
#include "tapp/path.hpp"
#include "tapp/threat.hpp"

namespace tapp {

struct SmoothOptions {
    // A shortcut is accepted only when its sampled objective
    // (length + weight * exposure) beats the sub-path it replaces.
    double max_cost_increase = 0.0;
    // It may not raise the exposure integral of the replaced sub-path by more
    // than this fraction, so shortening cannot quietly trade away safety.
    double max_exposure_increase = 0.25;
    double sample_step = 0.25;
};

// Greedy shortcutting: from each anchor, jump to the farthest later vertex whose
// straight segment is collision-free and passes both guards. Exposure is
// integrated along the candidate chord (not just its endpoints), so a shortcut
// across a threat ring is correctly rejected.
Path smooth_path(const Path& input, const GridMap& map, const ThreatField& field,
                 double threat_weight, const SmoothOptions& options = {});

}  // namespace tapp
