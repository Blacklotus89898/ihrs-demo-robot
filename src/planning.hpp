#pragma once

// Plans on the map with four different planners, measures their paths, picks one and
// follows it. No messaging here.

#include "mapping.hpp"
#include "messages.hpp"
#include "robot.hpp"

#include <ihrs/algo/planning/graph_search/astar.hpp>
#include <ihrs/algo/planning/sampling_based/prm.hpp>
#include <ihrs/algo/planning/sampling_based/rrt.hpp>
#include <ihrs/algo/planning/sampling_based/rrt_star.hpp>
#include <ihrs/algo/planning/space.hpp>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <vector>

using ihrs::algo::Vector2;
namespace ap = ihrs::algo::planning;

inline constexpr double kRobotRadius = 0.15;
inline constexpr double kMargin = 0.12;                     // kept between robot and obstacle
inline constexpr double kGrow = kRobotRadius + kMargin;     // obstacles grow by this
inline constexpr double kStartBubble = 0.3;                 // always free around the robot

/// The map as a planner needs it: which cells the robot's centre must avoid.
struct Terrain {
    double origin_x = 0, origin_y = 0, resolution = 0.05;
    int width = 0, height = 0;
    std::vector<std::uint8_t> blocked; // 1: an obstacle is within kGrow
    std::vector<Vector2> obstacles;    // centres of the occupied cells

    [[nodiscard]] bool cell_blocked(int i, int j) const {
        return i < 0 || j < 0 || i >= width || j >= height || blocked[j * width + i] != 0;
    }
    [[nodiscard]] int col(double x) const {
        return static_cast<int>(std::floor((x - origin_x) / resolution));
    }
    [[nodiscard]] int row(double y) const {
        return static_cast<int>(std::floor((y - origin_y) / resolution));
    }
    [[nodiscard]] Vector2 centre(int i, int j) const {
        return {origin_x + (i + 0.5) * resolution, origin_y + (j + 0.5) * resolution};
    }
    /// Distance from a robot centred at p to the nearest obstacle cell's edge.
    [[nodiscard]] double clearance(const Vector2& p) const {
        double best = std::numeric_limits<double>::infinity();
        for (const Vector2& o : obstacles) {
            best = std::min(best, (o - p).norm());
        }
        return best - resolution / 2 - kRobotRadius;
    }
};

/// Occupied cells (more likely than not) grow by kGrow; unknown cells count as free.
inline Terrain terrain_of(const Map& m) {
    Terrain t{m.origin_x, m.origin_y, m.resolution, m.width, m.height,
              std::vector<std::uint8_t>(static_cast<std::size_t>(m.width * m.height), 0), {}};
    const int reach = static_cast<int>(std::ceil(kGrow / m.resolution));
    for (int j = 0; j < m.height; ++j) {
        for (int i = 0; i < m.width; ++i) {
            const std::uint8_t c = m.cell[j * m.width + i];
            if (c == kUnknown || c <= 50) {
                continue;
            }
            const Vector2 o = t.centre(i, j);
            t.obstacles.push_back(o);
            for (int dj = -reach; dj <= reach; ++dj) {
                for (int di = -reach; di <= reach; ++di) {
                    const int a = i + di;
                    const int b = j + dj;
                    if (a >= 0 && b >= 0 && a < m.width && b < m.height &&
                        (t.centre(a, b) - o).norm() <= kGrow + m.resolution / 2) {
                        t.blocked[b * m.width + a] = 1;
                    }
                }
            }
        }
    }
    return t;
}

/// Free where the terrain is, and always right around the robot, so that it can leave a
/// spot that has become blocked.
inline ap::Space space_of(const Terrain& t, const Vector2& start) {
    ap::Space s;
    s.min = Vector2(t.origin_x, t.origin_y);
    s.max = Vector2(t.origin_x + t.width * t.resolution, t.origin_y + t.height * t.resolution);
    s.resolution = 0.02;
    s.is_free = [&t, start](const Vector2& p) {
        return (p - start).norm() < kStartBubble || !t.cell_blocked(t.col(p.x()), t.row(p.y()));
    };
    return s;
}

/// Each planner as the demo tunes it for a 4 m room.
inline std::vector<Vector2> run_planner(PlannerId id, const Terrain& t, const Vector2& start,
                                        const Vector2& goal, std::uint32_t seed) {
    const ap::Space space = space_of(t, start);
    switch (id) {
    case kAStar: {
        ap::GridMap grid(t.width, t.height);
        for (int j = 0; j < t.height; ++j) {
            for (int i = 0; i < t.width; ++i) {
                if (!space.is_free(t.centre(i, j))) {
                    grid.setObstacle(i, j);
                }
            }
        }
        const auto cells = ap::AStar::plan(grid, {t.col(start.x()), t.row(start.y())},
                                           {t.col(goal.x()), t.row(goal.y())}, true);
        if (cells.empty()) {
            return {};
        }
        std::vector<Vector2> path{start};
        for (std::size_t k = 1; k + 1 < cells.size(); ++k) {
            path.push_back(t.centre(cells[k].x, cells[k].y));
        }
        path.push_back(goal);
        return path;
    }
    case kPrm: {
        ap::PRM prm(400, 0.8, seed);
        prm.buildRoadmap(space); // anew each time: the map changes
        return prm.plan(start, goal);
    }
    case kRrt:
        return ap::RRT(0.25, 5000, 0.1, seed).plan(space, start, goal);
    case kRrtStar:
        return ap::RRTStar(0.25, 1200, 0.6, 0.05, seed).plan(space, start, goal);
    default:
        return {};
    }
}

/// The path as a message, measured: length, turning and the smallest clearance.
inline Path to_message(PlannerId id, int waypoint, double time, const std::vector<Vector2>& path,
                       double compute_ms, const Terrain& t) {
    Path m{time, id, waypoint, 0, static_cast<float>(compute_ms), 0, 0, 0, {}, {}};
    if (path.size() < 2) {
        return m;
    }
    // Keep at most kMaxPath points, always the last one.
    const std::size_t step = (path.size() + kMaxPath - 2) / (kMaxPath - 1);
    std::vector<Vector2> kept;
    for (std::size_t i = 0; i < path.size(); i += step) {
        kept.push_back(path[i]);
    }
    if (kept.back() != path.back()) {
        kept.push_back(path.back());
    }
    double turning = 0;
    double clearance = std::numeric_limits<double>::infinity();
    for (std::size_t i = 0; i < kept.size(); ++i) {
        m.x[i] = static_cast<float>(kept[i].x());
        m.y[i] = static_cast<float>(kept[i].y());
        if (i >= 2) {
            const Vector2 a = kept[i - 1] - kept[i - 2];
            const Vector2 b = kept[i] - kept[i - 1];
            turning += std::abs(wrap(std::atan2(b.y(), b.x()) - std::atan2(a.y(), a.x())));
        }
        if (i >= 1) { // every 5 cm along the segment
            const Vector2 a = kept[i - 1];
            const Vector2 b = kept[i];
            const int n = std::max(1, static_cast<int>((b - a).norm() / 0.05));
            for (int k = 0; k <= n; ++k) {
                const Vector2 p = a + (b - a) * (static_cast<double>(k) / n);
                if ((p - path.front()).norm() >= kStartBubble) { // the start is not chosen
                    clearance = std::min(clearance, t.clearance(p));
                }
            }
        }
    }
    m.count = static_cast<std::int32_t>(kept.size());
    m.length = static_cast<float>(ap::pathLength(kept));
    m.turning = static_cast<float>(turning);
    m.clearance = static_cast<float>(std::isfinite(clearance) ? clearance : 9.0);
    return m;
}

/// Lower is better: metres of path, plus penalties for turning, for passing close to
/// obstacles, and for planning slowly.
inline double cost_of(const Path& p) {
    constexpr double kPerRadian = 0.15;    // m per radian of turning
    constexpr double kWantedClear = 0.25;  // m; closer than this costs
    constexpr double kPerMetreClose = 6.0; // m per metre closer than that
    constexpr double kPerSecond = 2.0;     // m per second of planning
    return p.length + kPerRadian * p.turning +
           kPerMetreClose * std::max(0.0, kWantedClear - static_cast<double>(p.clearance)) +
           kPerSecond * p.compute_ms / 1000.0;
}

/// The planner whose path costs least, or -1 if none has one. The current choice stays
/// unless another is cheaper by 10% and by 0.15 m, so the robot does not switch back and
/// forth between paths that are nearly the same.
inline int choose(const Path* const (&paths)[kPlanners], int current) {
    int best = -1;
    for (int i = 0; i < kPlanners; ++i) {
        if (paths[i] != nullptr && paths[i]->count >= 2 &&
            (best < 0 || cost_of(*paths[i]) < cost_of(*paths[best]))) {
            best = i;
        }
    }
    if (best >= 0 && current >= 0 && current != best && paths[current] != nullptr &&
        paths[current]->count >= 2 &&
        (cost_of(*paths[best]) > 0.9 * cost_of(*paths[current]) ||
         cost_of(*paths[best]) > cost_of(*paths[current]) - 0.15)) {
        return current;
    }
    return best;
}

/// Steers along the path: towards the point kLookahead further along than the closest one.
inline Twist follow(const Path& p, const Odom& s) {
    constexpr double kLookahead = 0.35;
    const Vector2 here(s.x, s.y);
    const auto at = [&](int i) { return Vector2(p.x[i], p.y[i]); };
    int closest = 0;
    for (int i = 1; i < p.count; ++i) {
        if ((at(i) - here).norm() < (at(closest) - here).norm()) {
            closest = i;
        }
    }
    int target = closest;
    while (target + 1 < p.count && (at(target) - here).norm() < kLookahead) {
        ++target;
    }
    const Vector2 aim = at(target) - here;
    const double error = wrap(std::atan2(aim.y(), aim.x()) - s.theta);
    const double to_end = (at(p.count - 1) - here).norm();
    const double wanted = std::min(0.8, 1.5 * to_end);
    return {wanted * std::max(0.0, std::cos(error)), std::clamp(3 * error, -3.0, 3.0)};
}
