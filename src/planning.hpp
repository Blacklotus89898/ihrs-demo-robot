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
#include <numbers>
#include <optional>
#include <vector>

using ihrs::algo::Vector2;
namespace ap = ihrs::algo::planning;

/// How big the robot is to the planners.
struct Body {
    double radius;       // m
    double margin;       // m kept between the robot and anything it must avoid
    double start_bubble; // m around the robot that always counts as free
};
inline constexpr Body kRoomRobot{0.15, 0.12, 0.3}; // the 2D robot in its 4 m room
inline constexpr Body kRover{0.4, 0.15, 0.6};      // the 3D rover on the hills

/// How hard each planner tries, and how finely it checks edges.
struct Tuning {
    int prm_samples;
    double prm_radius;
    double rrt_step;
    int rrt_iterations;
    double rrtstar_step;
    int rrtstar_iterations;
    double rrtstar_rewire;
    double edge_resolution; // m between the points checked along an edge
};
inline constexpr Tuning kRoomTuning{400, 0.8, 0.25, 5000, 0.25, 1200, 0.6, 0.02};
inline constexpr Tuning kHillsTuning{900, 2.0, 0.5, 8000, 0.5, 2000, 1.5, 0.05};

/// The map as a planner needs it: which cells the robot's centre must avoid and, on the
/// hills, the height and slope of each cell.
struct Terrain {
    double origin_x = 0, origin_y = 0, resolution = 0.05;
    int width = 0, height = 0;
    std::vector<std::uint8_t> blocked; // 1: an obstacle is within radius + margin
    std::vector<Vector2> obstacles;    // centres of the cells to avoid
    Body body = kRoomRobot;
    std::vector<float> heights; // m, NaN: unknown; empty in 2D
    std::vector<float> slopes;  // rad, NaN: unknown; empty in 2D

    [[nodiscard]] bool inside(int i, int j) const {
        return i >= 0 && j >= 0 && i < width && j < height;
    }
    [[nodiscard]] bool cell_blocked(int i, int j) const {
        return !inside(i, j) || blocked[j * width + i] != 0;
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
        return best - resolution / 2 - body.radius;
    }
    /// Height and slope at p, NaN where unknown, outside or in 2D.
    [[nodiscard]] float height_at(const Vector2& p) const { return at(heights, p); }
    [[nodiscard]] float slope_at(const Vector2& p) const { return at(slopes, p); }

    /// Marks cell (i, j) as one to avoid, and every cell whose centre is within radius +
    /// margin of it as blocked.
    void avoid(int i, int j) {
        const double grow = body.radius + body.margin;
        const int reach = static_cast<int>(std::ceil(grow / resolution));
        const Vector2 o = centre(i, j);
        obstacles.push_back(o);
        for (int b = j - reach; b <= j + reach; ++b) {
            for (int a = i - reach; a <= i + reach; ++a) {
                if (inside(a, b) && (centre(a, b) - o).norm() <= grow + resolution / 2) {
                    blocked[b * width + a] = 1;
                }
            }
        }
    }

private:
    [[nodiscard]] float at(const std::vector<float>& layer, const Vector2& p) const {
        const int i = col(p.x());
        const int j = row(p.y());
        return layer.empty() || !inside(i, j) ? std::numeric_limits<float>::quiet_NaN()
                                              : layer[j * width + i];
    }
};

/// Occupied cells (more likely than not) are avoided; unknown cells count as free.
inline Terrain terrain_of(const Map& m) {
    Terrain t{m.origin_x, m.origin_y, m.resolution, m.width, m.height,
              std::vector<std::uint8_t>(static_cast<std::size_t>(m.width * m.height), 0), {},
              kRoomRobot, {}, {}};
    for (int j = 0; j < m.height; ++j) {
        for (int i = 0; i < m.width; ++i) {
            const std::uint8_t c = m.cell[j * m.width + i];
            if (c != kUnknown && c > 50) {
                t.avoid(i, j);
            }
        }
    }
    return t;
}

/// Too steep or too high a step is avoided, by the rover's size; unknown cells count as free.
/// A message claiming more than 160 x 160 cells is read as 160 x 160.
inline Terrain terrain_of(const TerrainMap& m) {
    const int width = std::clamp(m.width, 0, kElevationCells);
    const int height = std::clamp(m.height, 0, kElevationCells);
    const auto cells = static_cast<std::size_t>(width * height);
    Terrain t{m.origin_x, m.origin_y, m.resolution, width, height,
              std::vector<std::uint8_t>(cells, 0), {}, kRover,
              std::vector<float>(cells), std::vector<float>(cells)};
    for (int j = 0; j < height; ++j) {
        for (int i = 0; i < width; ++i) {
            const int k = j * width + i;
            const int from = k; // read as a width-wide grid: never past the arrays
            t.heights[k] = m.h[from];
            t.slopes[k] = m.slope[from];
            if (m.cost[from] == kCellBlocked) {
                t.avoid(i, j);
            }
        }
    }
    return t;
}

/// Free where the terrain is, and always right around the robot, so that it can leave a
/// spot that has become blocked.
inline ap::Space space_of(const Terrain& t, const Vector2& start, double edge_resolution = 0.02) {
    ap::Space s;
    s.min = Vector2(t.origin_x, t.origin_y);
    s.max = Vector2(t.origin_x + t.width * t.resolution, t.origin_y + t.height * t.resolution);
    s.resolution = edge_resolution;
    s.is_free = [&t, start](const Vector2& p) {
        return (p - start).norm() < t.body.start_bubble ||
               !t.cell_blocked(t.col(p.x()), t.row(p.y()));
    };
    return s;
}

/// Where to plan to: the goal itself, or if the rover cannot stand there (a rock's margin
/// covers it) the centre of the nearest cell it can stand on, within `within` metres. With
/// none that near, the goal as it was. The route counts reaching that spot as reaching the goal.
inline Vector2 reachable_goal(const Terrain& t, const Vector2& goal, double within = 1.0) {
    const int gi = t.col(goal.x());
    const int gj = t.row(goal.y());
    if (!t.cell_blocked(gi, gj)) {
        return goal;
    }
    const int reach = static_cast<int>(std::ceil(within / t.resolution));
    std::optional<Vector2> best;
    for (int j = gj - reach; j <= gj + reach; ++j) {
        for (int i = gi - reach; i <= gi + reach; ++i) {
            if (t.cell_blocked(i, j)) {
                continue;
            }
            const Vector2 c = t.centre(i, j);
            const double d = (c - goal).norm();
            if (d <= within && (!best || d < (*best - goal).norm())) {
                best = c;
            }
        }
    }
    return best.value_or(goal);
}

/// Runs one planner, tuned for the 4 m room (kRoomTuning) or the hills (kHillsTuning).
inline std::vector<Vector2> run_planner(PlannerId id, const Terrain& t, const Vector2& start,
                                        const Vector2& goal, std::uint32_t seed,
                                        const Tuning& tune = kRoomTuning) {
    const ap::Space space = space_of(t, start, tune.edge_resolution);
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
        ap::PRM prm(tune.prm_samples, tune.prm_radius, seed);
        prm.buildRoadmap(space); // anew each time: the map changes
        return prm.plan(start, goal);
    }
    case kRrt:
        return ap::RRT(tune.rrt_step, tune.rrt_iterations, 0.1, seed).plan(space, start, goal);
    case kRrtStar:
        return ap::RRTStar(tune.rrtstar_step, tune.rrtstar_iterations, tune.rrtstar_rewire, 0.05,
                           seed)
            .plan(space, start, goal);
    default:
        return {};
    }
}

/// The path as a message, measured: length, turning, the smallest clearance and, on the
/// hills, the metres climbed and the steepest slope crossed.
inline Path to_message(PlannerId id, int waypoint, double time, const std::vector<Vector2>& path,
                       double compute_ms, const Terrain& t) {
    Path m{time, id, waypoint, 0, static_cast<float>(compute_ms), 0, 0, 0, {}, {}, 0, 0};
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
    double climb = 0;
    double steepest = 0;
    float last_height = std::numeric_limits<float>::quiet_NaN(); // unknown cells are skipped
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
                if ((p - path.front()).norm() >= t.body.start_bubble) { // the start is not chosen
                    clearance = std::min(clearance, t.clearance(p));
                }
                const float h = t.height_at(p);
                if (!std::isnan(h)) {
                    climb += std::isnan(last_height) ? 0.0 : std::max(0.0F, h - last_height);
                    last_height = h;
                }
                const float slope = t.slope_at(p);
                if (!std::isnan(slope)) {
                    steepest = std::max(steepest, static_cast<double>(slope));
                }
            }
        }
    }
    m.count = static_cast<std::int32_t>(kept.size());
    m.length = static_cast<float>(ap::pathLength(kept));
    m.turning = static_cast<float>(turning);
    m.clearance = static_cast<float>(std::isfinite(clearance) ? clearance : 9.0);
    m.climb = static_cast<float>(climb);
    m.steepest = static_cast<float>(steepest);
    return m;
}

/// Lower is better: metres of path, plus penalties for turning, for passing close to
/// obstacles, for planning slowly and, on the hills, for climbing and for steep ground.
inline double cost_of(const Path& p) {
    constexpr double kPerRadian = 0.15;    // m per radian of turning
    constexpr double kWantedClear = 0.25;  // m; closer than this costs
    constexpr double kPerMetreClose = 6.0; // m per metre closer than that
    constexpr double kPerSecond = 2.0;     // m per second of planning
    constexpr double kPerMetreUp = 3.0;    // m per metre climbed
    constexpr double kEasySlope = 15 * std::numbers::pi / 180; // steeper than this costs
    constexpr double kPerRadianSteep = 4.0; // m per radian steeper than that
    return p.length + kPerRadian * p.turning +
           kPerMetreClose * std::max(0.0, kWantedClear - static_cast<double>(p.clearance)) +
           kPerSecond * p.compute_ms / 1000.0 + kPerMetreUp * p.climb +
           kPerRadianSteep * std::max(0.0, static_cast<double>(p.steepest) - kEasySlope);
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

/// The point of a path (count > 0) to aim at: the first one, from the closest on, at least
/// `lookahead` away, else the last.
inline int aim_point(const Path& p, const Vector2& here, double lookahead) {
    const auto at = [&](int i) { return Vector2(p.x[i], p.y[i]); };
    int closest = 0;
    for (int i = 1; i < p.count; ++i) {
        if ((at(i) - here).norm() < (at(closest) - here).norm()) {
            closest = i;
        }
    }
    int target = closest;
    while (target + 1 < p.count && (at(target) - here).norm() < lookahead) {
        ++target;
    }
    return target;
}

/// Steers along the path: towards the point `lookahead` further along than the closest one.
inline Twist follow(const Path& p, const Odom& s, double lookahead = 0.35) {
    const Vector2 here(s.x, s.y);
    const auto at = [&](int i) { return Vector2(p.x[i], p.y[i]); };
    const int target = aim_point(p, here, lookahead);
    const Vector2 aim = at(target) - here;
    const double error = wrap(std::atan2(aim.y(), aim.x()) - s.theta);
    const double to_end = (at(p.count - 1) - here).norm();
    const double wanted = std::min(0.8, 1.5 * to_end);
    return {wanted * std::max(0.0, std::cos(error)), std::clamp(3 * error, -3.0, 3.0)};
}

/// How much of its speed the rover keeps when tilted: all of it up to 10 degrees, then less
/// and less down to 30% at 25 degrees, and none from 30 degrees on, where it could tip over.
inline double slow_down(double roll, double pitch) {
    constexpr double kDeg = std::numbers::pi / 180;
    const double tilt = std::max(std::abs(roll), std::abs(pitch));
    if (tilt >= 30 * kDeg) {
        return 0;
    }
    if (tilt <= 10 * kDeg) {
        return 1;
    }
    return std::max(0.3, 1 - 0.7 * (tilt - 10 * kDeg) / (15 * kDeg));
}

/// A path counts as fresh for this long (simulated s) after it was planned: planners replan
/// every second.
inline constexpr double kFreshPath = 2.5;

/// When the rover holds still, whoever drives it (controller or rl_driver): without a fresh
/// path to its goal (path is nullptr), within kHoldDistance of the goal (the arm may be working)
/// or tilted 30 degrees or more, where it could tip over.
inline bool hold_still(const Path* path, const Goal& goal, const Odom& s, const Pose3d& pose) {
    return path == nullptr || std::hypot(goal.x - s.x, goal.y - s.y) < kHoldDistance ||
           slow_down(pose.roll, pose.pitch) == 0;
}

/// What the controller sends. path: a fresh path to the current goal, or nullptr. pose:
/// the rover's tilt on the hills, or nullptr for the 2D robot. Without a path the 2D robot
/// drives straight at its goal; the rover stops and waits for one, since straight ahead may
/// be a ridge. On the hills it looks further ahead, slows down with the tilt, and holds still
/// within kHoldDistance of its goal.
inline Twist autopilot(const Path* path, const Goal& goal, const Odom& s, const Pose3d* pose) {
    if (pose == nullptr) {
        return path != nullptr ? follow(*path, s) : drive_to(goal, s);
    }
    if (hold_still(path, goal, s, *pose)) {
        return {0, 0};
    }
    Twist cmd = follow(*path, s, 0.8);
    const double keep = slow_down(pose->roll, pose->pitch);
    cmd.speed *= keep;
    cmd.turn_rate *= keep;
    return cmd;
}
