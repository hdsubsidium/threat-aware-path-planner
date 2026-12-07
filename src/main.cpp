// Command-line front end: load a scenario, run both planners, smooth the paths
// and write an SVG map.
#include <cctype>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

#include "tapp/astar.hpp"
#include "tapp/rrtstar.hpp"
#include "tapp/scenario.hpp"
#include "tapp/smoothing.hpp"
#include "tapp/svg.hpp"

namespace {

struct Args {
    std::string scenario_path;
    std::string svg_path;
    bool write_svg = true;
    bool help = false;
    std::optional<double> weight;
    std::optional<int> rrt_iterations;
    std::uint64_t seed = 0x5EED1234ULL;
};

void usage(std::ostream& out) {
    out << "threat-aware-path-planner\n"
           "Usage: tapp_cli <scenario.txt> [options]\n\n"
           "Options:\n"
           "  --svg <path>      write the map to this file (default docs/<scenario>.svg)\n"
           "  --no-svg          skip SVG output\n"
           "  --weight <w>      override the threat weight from the scenario (>= 0)\n"
           "  --rrt-iters <n>   override the RRT* iteration budget (100..200000)\n"
           "  --seed <n>        RRT* random seed, unsigned 64-bit (default 1592594996)\n"
           "  -h, --help        show this message\n";
}

double parse_double(const std::string& text, const char* flag) {
    std::size_t used = 0;
    const double value = std::stod(text, &used);
    if (used != text.size() || !std::isfinite(value)) {
        throw std::runtime_error(std::string("invalid number for ") + flag + ": " + text);
    }
    return value;
}

int parse_int(const std::string& text, const char* flag) {
    std::size_t used = 0;
    const int value = std::stoi(text, &used);
    if (used != text.size()) {
        throw std::runtime_error(std::string("invalid integer for ") + flag + ": " + text);
    }
    return value;
}

std::uint64_t parse_u64(const std::string& text, const char* flag) {
    if (text.empty() || !std::isdigit(static_cast<unsigned char>(text.front()))) {
        throw std::runtime_error(std::string("invalid unsigned integer for ") + flag + ": " +
                                 text);
    }
    std::size_t used = 0;
    const unsigned long long value = std::stoull(text, &used);
    if (used != text.size()) {
        throw std::runtime_error(std::string("invalid unsigned integer for ") + flag + ": " +
                                 text);
    }
    return static_cast<std::uint64_t>(value);
}

Args parse_args(int argc, char** argv) {
    Args args;
    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        auto next_value = [&](const char* flag) -> std::string {
            if (i + 1 >= argc) {
                throw std::runtime_error(std::string("missing value after ") + flag);
            }
            return argv[++i];
        };

        if (arg == "-h" || arg == "--help") {
            args.help = true;
        } else if (arg == "--svg") {
            args.svg_path = next_value("--svg");
        } else if (arg == "--no-svg") {
            args.write_svg = false;
        } else if (arg == "--weight") {
            const double w = parse_double(next_value("--weight"), "--weight");
            if (w < 0.0) {
                throw std::runtime_error("--weight must be non-negative");
            }
            args.weight = w;
        } else if (arg == "--rrt-iters") {
            const int iters = parse_int(next_value("--rrt-iters"), "--rrt-iters");
            if (iters < 100 || iters > 200000) {
                throw std::runtime_error("--rrt-iters must be in 100..200000");
            }
            args.rrt_iterations = iters;
        } else if (arg == "--seed") {
            args.seed = parse_u64(next_value("--seed"), "--seed");
        } else if (!arg.empty() && arg.front() == '-') {
            throw std::runtime_error("unknown option: " + arg);
        } else if (args.scenario_path.empty()) {
            args.scenario_path = arg;
        } else {
            throw std::runtime_error("unexpected extra argument: " + arg);
        }
    }
    return args;
}

void print_metrics(const std::string& label, const tapp::PathMetrics& metrics,
                   const tapp::PathMetrics* baseline) {
    std::cout << "  " << std::left << std::setw(9) << label << std::right << "length "
              << std::setw(7) << std::fixed << std::setprecision(1) << metrics.length << " m"
              << "   exposure " << std::setw(7) << std::setprecision(2) << metrics.exposure
              << "   peak " << std::setw(5) << metrics.peak << "   cost " << std::setw(7)
              << metrics.cost;
    if (baseline != nullptr && baseline->length > 0.0) {
        const double d_length =
            100.0 * (metrics.length - baseline->length) / baseline->length;
        std::cout << "   (" << std::showpos << std::setprecision(1) << d_length << "% length";
        if (baseline->exposure > 0.0) {
            const double d_exposure =
                100.0 * (metrics.exposure - baseline->exposure) / baseline->exposure;
            std::cout << ", " << d_exposure << "% exposure";
        }
        std::cout << std::noshowpos << ")";
    }
    std::cout << "\n";
}

}  // namespace

int main(int argc, char** argv) {
    std::ios::sync_with_stdio(false);

    Args args;
    try {
        args = parse_args(argc, argv);
    } catch (const std::exception& error) {
        std::cerr << "error: " << error.what() << "\n\n";
        usage(std::cerr);
        return 2;
    }

    if (args.help) {
        usage(std::cout);
        return 0;
    }
    if (args.scenario_path.empty()) {
        usage(std::cerr);
        return 2;
    }

    tapp::Scenario scenario;
    try {
        scenario = tapp::load_scenario(args.scenario_path);
    } catch (const std::exception& error) {
        std::cerr << "error: " << error.what() << "\n";
        return 2;
    }

    if (args.weight.has_value()) {
        scenario.threat_weight = *args.weight;
    }
    if (args.rrt_iterations.has_value()) {
        scenario.rrt_iterations = *args.rrt_iterations;
    }

    const tapp::GridMap map = tapp::GridMap::from_field(
        scenario.field, scenario.width, scenario.height, scenario.cell_size);

    std::cout << "Scenario : " << args.scenario_path << "\n";
    std::cout << "Grid     : " << map.width() << " x " << map.height() << " cells @ "
              << std::fixed << std::setprecision(2) << map.cell_size() << " m  ("
              << map.cell_count() << " cells, " << map.blocked_cells() << " blocked)\n";
    std::cout << "Start    : (" << scenario.start.x << ", " << scenario.start.y << ")   goal ("
              << scenario.goal.x << ", " << scenario.goal.y << ")\n";
    std::cout << "Threat   : " << scenario.field.zones().size() << " rings, "
              << scenario.field.no_fly_zones().size() << " no-fly areas, weight "
              << std::setprecision(1) << scenario.threat_weight << "\n\n";

    tapp::PlannerOptions planner_options;
    planner_options.threat_weight = scenario.threat_weight;

    const tapp::AStarResult astar =
        tapp::plan_astar(map, scenario.field, scenario.start, scenario.goal, planner_options);

    tapp::Path astar_smoothed;
    tapp::PathMetrics astar_raw_metrics;
    tapp::PathMetrics astar_smoothed_metrics;

    std::cout << "A*  (threat-weighted grid search)\n";
    if (!astar.success) {
        std::cout << "  no path found (" << astar.expanded_nodes << " nodes expanded)\n\n";
    } else {
        astar_raw_metrics =
            tapp::evaluate(astar.path, scenario.field, scenario.threat_weight);
        astar_smoothed = tapp::smooth_path(astar.path, map, scenario.field,
                                           scenario.threat_weight);
        astar_smoothed_metrics =
            tapp::evaluate(astar_smoothed, scenario.field, scenario.threat_weight);

        std::cout << "  expanded " << astar.expanded_nodes << " nodes in " << std::setprecision(1)
                  << astar.elapsed_ms << " ms\n";
        print_metrics("raw", astar_raw_metrics, nullptr);
        print_metrics("smoothed", astar_smoothed_metrics, &astar_raw_metrics);
        std::cout << "\n";
    }

    tapp::RrtOptions rrt_options;
    rrt_options.max_iterations = scenario.rrt_iterations;
    rrt_options.threat_weight = scenario.threat_weight;
    rrt_options.seed = args.seed;

    const tapp::RrtResult rrt =
        tapp::plan_rrt_star(map, scenario.field, scenario.start, scenario.goal, rrt_options);

    tapp::Path rrt_smoothed;
    tapp::PathMetrics rrt_raw_metrics;
    tapp::PathMetrics rrt_smoothed_metrics;

    std::cout << "RRT* (" << scenario.rrt_iterations << " iterations, seed " << args.seed << ")\n";
    if (!rrt.success) {
        std::cout << "  no path found (" << rrt.nodes << " nodes sampled)\n\n";
    } else {
        rrt_raw_metrics = tapp::evaluate(rrt.path, scenario.field, scenario.threat_weight);
        rrt_smoothed = tapp::smooth_path(rrt.path, map, scenario.field, scenario.threat_weight);
        rrt_smoothed_metrics =
            tapp::evaluate(rrt_smoothed, scenario.field, scenario.threat_weight);

        std::cout << "  sampled " << rrt.nodes << " nodes in " << std::setprecision(1)
                  << rrt.elapsed_ms << " ms\n";
        print_metrics("raw", rrt_raw_metrics, nullptr);
        print_metrics("smoothed", rrt_smoothed_metrics, &rrt_raw_metrics);
        std::cout << "\n";
    }

    if (args.write_svg) {
        std::string svg_path = args.svg_path;
        if (svg_path.empty()) {
            svg_path = "docs/" + scenario.name + ".svg";
        }
        const std::filesystem::path target(svg_path);
        if (target.has_parent_path()) {
            std::error_code ec;
            std::filesystem::create_directories(target.parent_path(), ec);
            if (ec) {
                std::cerr << "error: cannot create " << target.parent_path().string() << ": "
                          << ec.message() << "\n";
                return 2;
            }
        }

        std::vector<tapp::PathLayer> layers;
        if (astar.success) {
            layers.push_back({"A* raw", astar.path, "#f4a582", 1.4, true});
            layers.push_back({"A* smoothed", astar_smoothed, "#b2182b", 2.6, false});
        }
        if (rrt.success) {
            layers.push_back({"RRT* raw", rrt.path, "#92c5de", 1.4, true});
            layers.push_back({"RRT* smoothed", rrt_smoothed, "#2166ac", 2.6, false});
        }

        tapp::SvgOptions svg_options;
        svg_options.title = "Threat-aware route plan - " + scenario.name;
        svg_options.subtitle = "A* red, RRT* blue; dashed lines are raw planner output; "
                               "threat weight " +
                               tapp::format_weight(scenario.threat_weight);

        std::ofstream file(svg_path);
        if (!file) {
            std::cerr << "error: cannot write " << svg_path << "\n";
            return 2;
        }
        tapp::write_svg(file, map, scenario.field, layers, svg_options);
        if (!file) {
            std::cerr << "error: failed while writing " << svg_path << "\n";
            return 2;
        }
        std::cout << "SVG      : " << svg_path << "\n";
    }

    if (!astar.success && !rrt.success) {
        return 1;
    }
    return 0;
}
