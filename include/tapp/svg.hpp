// Minimal SVG renderer for maps, threat fields and planned paths.
#pragma once

#include <ostream>
#include <string>
#include <vector>

#include "tapp/grid_map.hpp"
#include "tapp/path.hpp"
#include "tapp/threat.hpp"

namespace tapp {

struct PathLayer {
    std::string label;
    Path path;
    std::string color = "#d62728";
    double width = 2.4;
    bool dashed = false;
};

struct SvgOptions {
    double width_px = 960.0;
    double margin_px = 34.0;
    std::string title;
    std::string subtitle;
};

// World coordinates are metres; SVG y grows downwards, so the renderer flips
// the vertical axis. Threat rings are drawn as radial gradients matching the
// cosine falloff used by the planner.
void write_svg(std::ostream& out, const GridMap& map, const ThreatField& field,
               const std::vector<PathLayer>& layers, const SvgOptions& options);

// Formats a threat weight for display without dropping a fractional part
// (0.5 must not become 0).
std::string format_weight(double value);

std::string render_svg(const GridMap& map, const ThreatField& field,
                       const std::vector<PathLayer>& layers, const SvgOptions& options);

}  // namespace tapp
