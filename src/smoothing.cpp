#include "tapp/smoothing.hpp"

#include <algorithm>

namespace tapp {

Path smooth_path(const Path& input, const GridMap& map, const ThreatField& field,
                 double threat_weight, const SmoothOptions& options) {
    if (input.points.size() < 3) {
        return input;
    }

    Path output;
    output.points.reserve(input.points.size());
    output.points.push_back(input.points.front());

    std::size_t anchor = 0;
    const std::size_t n = input.points.size();

    while (anchor + 1 < n) {
        std::size_t best = anchor + 1;
        double original_cost = 0.0;      // sampled cost of the sub-path anchor..j
        double original_exposure = 0.0;  // sampled exposure of that sub-path

        const SegmentExposure first =
            measure_segment(input.points[anchor], input.points[anchor + 1], field,
                            options.sample_step);
        original_cost += distance(input.points[anchor], input.points[anchor + 1]) +
                         threat_weight * first.integral;
        original_exposure += first.integral;

        for (std::size_t j = anchor + 2; j < n; ++j) {
            const SegmentExposure leg =
                measure_segment(input.points[j - 1], input.points[j], field, options.sample_step);
            original_cost +=
                distance(input.points[j - 1], input.points[j]) + threat_weight * leg.integral;
            original_exposure += leg.integral;

            if (!map.segment_clear(input.points[anchor], input.points[j])) {
                continue;
            }

            const SegmentExposure chord =
                measure_segment(input.points[anchor], input.points[j], field, options.sample_step);
            const double chord_cost = distance(input.points[anchor], input.points[j]) +
                                      threat_weight * chord.integral;

            const double cost_allowance = original_cost * (1.0 + options.max_cost_increase) + 1e-9;
            const double exposure_allowance =
                original_exposure * (1.0 + options.max_exposure_increase) + 1e-9;
            if (chord_cost <= cost_allowance && chord.integral <= exposure_allowance) {
                best = j;
            }
        }

        output.points.push_back(input.points[best]);
        anchor = best;
    }

    return output;
}

}  // namespace tapp
