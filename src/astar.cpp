#include "tapp/astar.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <functional>
#include <limits>
#include <queue>

namespace tapp {
namespace {

constexpr double kInfinity = std::numeric_limits<double>::infinity();
constexpr double kSqrt2 = 1.4142135623730951;

struct OpenNode {
    double f = 0.0;
    int index = 0;
};

// std::priority_queue is a max-heap, so invert the comparison for a min-heap.
struct MinFirst {
    bool operator()(const OpenNode& a, const OpenNode& b) const { return a.f > b.f; }
};

double octile(Vec2 a, Vec2 b) {
    const double dx = std::abs(a.x - b.x);
    const double dy = std::abs(a.y - b.y);
    const double lo = std::min(dx, dy);
    const double hi = std::max(dx, dy);
    return hi + (kSqrt2 - 1.0) * lo;
}

}  // namespace

AStarResult plan_astar(const GridMap& map, const ThreatField& field, Vec2 start, Vec2 goal,
                       const PlannerOptions& options) {
    const auto t_begin = std::chrono::steady_clock::now();
    AStarResult result;

    if (map.cell_count() <= 0 || map.blocked_at(start) || map.blocked_at(goal)) {
        return result;
    }

    const int w = map.width();
    const int h = map.height();
    const int count = w * h;

    const auto [sx, sy] = map.to_cell(start);
    const auto [gx, gy] = map.to_cell(goal);
    if (!map.in_bounds(sx, sy) || !map.in_bounds(gx, gy)) {
        return result;
    }
    const int start_idx = sy * w + sx;
    const int goal_idx = gy * w + gx;
    const Vec2 goal_center = map.cell_center(gx, gy);

    std::vector<double> g(static_cast<std::size_t>(count), kInfinity);
    std::vector<int> parent(static_cast<std::size_t>(count), -1);
    std::vector<unsigned char> closed(static_cast<std::size_t>(count), 0);

    std::priority_queue<OpenNode, std::vector<OpenNode>, MinFirst> open;
    g[static_cast<std::size_t>(start_idx)] = 0.0;
    open.push({options.heuristic_weight * octile(map.cell_center(sx, sy), goal_center),
               start_idx});

    const int offsets[8][2] = {{1, 0}, {-1, 0}, {0, 1}, {0, -1},
                               {1, 1}, {1, -1}, {-1, 1}, {-1, -1}};

    bool found = false;
    std::size_t expanded = 0;

    while (!open.empty()) {
        const OpenNode current = open.top();
        open.pop();
        if (closed[static_cast<std::size_t>(current.index)] != 0) {
            continue;  // stale entry
        }
        closed[static_cast<std::size_t>(current.index)] = 1;
        ++expanded;

        if (current.index == goal_idx) {
            found = true;
            break;
        }

        const int cx = current.index % w;
        const int cy = current.index / w;
        const Vec2 here = map.cell_center(cx, cy);

        for (const auto& off : offsets) {
            const int dx = off[0];
            const int dy = off[1];
            if (!options.allow_diagonal && dx != 0 && dy != 0) {
                continue;
            }
            const int nx = cx + dx;
            const int ny = cy + dy;
            if (!map.in_bounds(nx, ny) || map.blocked(nx, ny)) {
                continue;
            }
            // Do not squeeze diagonally between two blocked cells.
            if (dx != 0 && dy != 0 && (map.blocked(cx + dx, cy) || map.blocked(cx, cy + dy))) {
                continue;
            }

            const int nidx = ny * w + nx;
            if (closed[static_cast<std::size_t>(nidx)] != 0) {
                continue;
            }

            const Vec2 next = map.cell_center(nx, ny);
            const double step_cost = edge_cost(here, next, field, options.threat_weight);
            const double tentative = g[static_cast<std::size_t>(current.index)] + step_cost;

            if (tentative + 1e-12 < g[static_cast<std::size_t>(nidx)]) {
                g[static_cast<std::size_t>(nidx)] = tentative;
                parent[static_cast<std::size_t>(nidx)] = current.index;
                const double heuristic = options.heuristic_weight * octile(next, goal_center);
                open.push({tentative + heuristic, nidx});
            }
        }
    }

    result.expanded_nodes = expanded;
    result.elapsed_ms = std::chrono::duration<double, std::milli>(
                            std::chrono::steady_clock::now() - t_begin)
                            .count();

    if (!found) {
        return result;
    }

    std::vector<int> cells;
    for (int idx = goal_idx; idx != -1; idx = parent[static_cast<std::size_t>(idx)]) {
        cells.push_back(idx);
    }
    std::reverse(cells.begin(), cells.end());

    result.path.points.reserve(cells.size() + 2);
    if (distance(start, map.cell_center(cells.front() % w, cells.front() / w)) > 1e-9) {
        result.path.points.push_back(start);
    }
    for (int idx : cells) {
        const Vec2 p = map.cell_center(idx % w, idx / w);
        if (result.path.points.empty() || distance(result.path.points.back(), p) > 1e-9) {
            result.path.points.push_back(p);
        }
    }
    if (distance(result.path.points.back(), goal) > 1e-9 &&
        map.segment_clear(result.path.points.back(), goal)) {
        result.path.points.push_back(goal);
    }

    result.success = result.path.points.size() >= 2;
    return result;
}

}  // namespace tapp
