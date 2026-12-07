#include "tapp/rrtstar.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <vector>

namespace tapp {
namespace {

// Small deterministic xorshift64* generator: no <random> distribution
// differences between standard libraries, so demo output is reproducible.
class Rng {
public:
    explicit Rng(std::uint64_t seed) : state_(seed != 0 ? seed : 0x9E3779B97F4A7C15ULL) {}

    double uniform() {  // [0, 1)
        state_ ^= state_ >> 12;
        state_ ^= state_ << 25;
        state_ ^= state_ >> 27;
        const std::uint64_t value = state_ * 2685821657736338717ULL;
        return static_cast<double>(value >> 11) * (1.0 / 9007199254740992.0);
    }

private:
    std::uint64_t state_;
};

struct Node {
    Vec2 point;
    int parent = -1;
    double cost = 0.0;
    std::vector<int> children;
};

constexpr double kInfinity = std::numeric_limits<double>::infinity();

Vec2 steer(Vec2 from, Vec2 to, double max_step) {
    const Vec2 delta = to - from;
    const double len = norm(delta);
    if (len <= max_step || len <= 1e-12) {
        return to;
    }
    return from + delta * (max_step / len);
}

}  // namespace

RrtResult plan_rrt_star(const GridMap& map, const ThreatField& field, Vec2 start, Vec2 goal,
                        const RrtOptions& options) {
    const auto t_begin = std::chrono::steady_clock::now();
    RrtResult result;

    if (map.cell_count() <= 0 || options.max_iterations <= 0 ||
        !std::isfinite(options.step_size) || options.step_size <= 0.0 ||
        !std::isfinite(options.rewire_radius) || options.rewire_radius < 0.0 ||
        !std::isfinite(options.goal_connect_radius) || options.goal_connect_radius < 0.0 ||
        !std::isfinite(options.threat_weight) || options.threat_weight < 0.0 ||
        map.blocked_at(start) || map.blocked_at(goal)) {
        return result;
    }

    Rng rng(options.seed);
    std::vector<Node> nodes;
    nodes.reserve(static_cast<std::size_t>(options.max_iterations) + 1);
    nodes.push_back({start, -1, 0.0, {}});

    const double min_x = map.origin().x;
    const double min_y = map.origin().y;
    const double max_x = min_x + static_cast<double>(map.width()) * map.cell_size();
    const double max_y = min_y + static_cast<double>(map.height()) * map.cell_size();

    int best_goal_parent = -1;
    double best_goal_cost = kInfinity;

    for (int iter = 0; iter < options.max_iterations; ++iter) {
        Vec2 sample;
        if (rng.uniform() < options.goal_bias) {
            sample = goal;
        } else {
            sample = {min_x + rng.uniform() * (max_x - min_x),
                      min_y + rng.uniform() * (max_y - min_y)};
        }
        if (map.blocked_at(sample)) {
            continue;
        }

        // Nearest node by Euclidean distance (linear scan is fine at this scale).
        int nearest = 0;
        double nearest_dist = kInfinity;
        for (std::size_t i = 0; i < nodes.size(); ++i) {
            const double d = distance(nodes[i].point, sample);
            if (d < nearest_dist) {
                nearest_dist = d;
                nearest = static_cast<int>(i);
            }
        }

        const Vec2 candidate = steer(nodes[static_cast<std::size_t>(nearest)].point, sample,
                                     options.step_size);
        if (map.blocked_at(candidate) ||
            !map.segment_clear(nodes[static_cast<std::size_t>(nearest)].point, candidate)) {
            continue;
        }

        // Collect neighbours once; used for best-parent selection and rewiring.
        std::vector<int> near;
        for (std::size_t i = 0; i < nodes.size(); ++i) {
            if (distance(nodes[i].point, candidate) <= options.rewire_radius) {
                near.push_back(static_cast<int>(i));
            }
        }

        int parent = nearest;
        double best_cost = nodes[static_cast<std::size_t>(nearest)].cost +
                           edge_cost(nodes[static_cast<std::size_t>(nearest)].point, candidate,
                                     field, options.threat_weight);

        for (int idx : near) {
            const Node& node = nodes[static_cast<std::size_t>(idx)];
            if (!map.segment_clear(node.point, candidate)) {
                continue;
            }
            const double cost =
                node.cost + edge_cost(node.point, candidate, field, options.threat_weight);
            if (cost < best_cost) {
                best_cost = cost;
                parent = idx;
            }
        }

        const int new_idx = static_cast<int>(nodes.size());
        nodes.push_back({candidate, parent, best_cost, {}});
        nodes[static_cast<std::size_t>(parent)].children.push_back(new_idx);

        for (int idx : near) {
            if (idx == parent || idx == 0) {
                continue;
            }
            Node& node = nodes[static_cast<std::size_t>(idx)];
            if (!map.segment_clear(candidate, node.point)) {
                continue;
            }
            const double rewire_cost =
                nodes[static_cast<std::size_t>(new_idx)].cost +
                edge_cost(candidate, node.point, field, options.threat_weight);
            if (rewire_cost + 1e-12 < node.cost) {
                const double delta = node.cost - rewire_cost;
                const int old_parent = node.parent;
                if (old_parent >= 0) {
                    auto& siblings = nodes[static_cast<std::size_t>(old_parent)].children;
                    siblings.erase(std::remove(siblings.begin(), siblings.end(), idx),
                                   siblings.end());
                }
                node.parent = new_idx;
                node.cost = rewire_cost;
                nodes[static_cast<std::size_t>(new_idx)].children.push_back(idx);

                // Propagate the cost reduction to descendants so later rewiring
                // and goal-cost comparisons use up-to-date costs.
                std::vector<int> stack(node.children.begin(), node.children.end());
                while (!stack.empty()) {
                    const int child_idx = stack.back();
                    stack.pop_back();
                    Node& child = nodes[static_cast<std::size_t>(child_idx)];
                    child.cost -= delta;
                    for (int grand : child.children) {
                        stack.push_back(grand);
                    }
                }
                if (best_goal_parent >= 0) {
                    const Node& gp = nodes[static_cast<std::size_t>(best_goal_parent)];
                    best_goal_cost =
                        gp.cost + edge_cost(gp.point, goal, field, options.threat_weight);
                }
            }
        }

        if (distance(candidate, goal) <= options.goal_connect_radius &&
            map.segment_clear(candidate, goal)) {
            const double goal_cost =
                nodes[static_cast<std::size_t>(new_idx)].cost +
                edge_cost(candidate, goal, field, options.threat_weight);
            if (goal_cost < best_goal_cost) {
                best_goal_cost = goal_cost;
                best_goal_parent = new_idx;
            }
        }
    }

    result.nodes = nodes.size();
    result.elapsed_ms = std::chrono::duration<double, std::milli>(
                            std::chrono::steady_clock::now() - t_begin)
                            .count();

    if (best_goal_parent < 0) {
        return result;
    }

    std::vector<Vec2> reversed;
    for (int idx = best_goal_parent; idx >= 0; idx = nodes[static_cast<std::size_t>(idx)].parent) {
        reversed.push_back(nodes[static_cast<std::size_t>(idx)].point);
    }
    result.path.points.assign(reversed.rbegin(), reversed.rend());
    if (distance(result.path.points.back(), goal) > 1e-9) {
        result.path.points.push_back(goal);
    }
    result.success = result.path.points.size() >= 2;
    return result;
}

}  // namespace tapp
