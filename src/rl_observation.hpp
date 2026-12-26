#pragma once

// What the learned driver sees, built the same way here and in training/observation.py: the
// table in docs/superpowers/plans/2026-12-26-rl-driver.md. A test (rl_parity) checks that the
// two agree.

#include "messages.hpp"
#include "planning.hpp"
#include "robot.hpp"

#include <algorithm>
#include <array>
#include <cmath>

inline constexpr int kRlObservation = 92;
inline constexpr int kRlPatch = 9;           // cells a side
inline constexpr double kRlPatchStep = 0.25; // m between them
inline constexpr double kRlLookahead = 0.8;  // m, as controller --3d
inline constexpr double kRlMaxToEnd = 3.0;   // m

/// A height grid: the true heights (Elevation) or the planners' map (TerrainMap).
struct HeightGrid {
    const float* h;
    double origin_x, origin_y, resolution;
    int width, height;
};

inline HeightGrid grid_of(const Elevation& e) {
    return {e.h, e.origin_x, e.origin_y, e.resolution, e.width, e.height};
}

inline HeightGrid grid_of(const TerrainMap& t) {
    return {t.h, t.origin_x, t.origin_y, t.resolution, t.width, t.height};
}

/// The path with points `spacing` apart, as the driver saw them in training (rover_env.py's
/// make_path): each leg of length L gets max(1, int(L / spacing)) evenly spaced points from its
/// start, then the path's end. The planners' paths can have points metres apart. A path too long
/// for kMaxPath keeps as many points as fit, then its true end.
inline Path densify(const Path& in, double spacing) {
    Path out = in;
    if (in.count < 2) {
        return out;
    }
    out.count = 0;
    for (int i = 0; i + 1 < in.count && out.count < kMaxPath - 1; ++i) {
        const double dx = in.x[i + 1] - in.x[i], dy = in.y[i + 1] - in.y[i];
        const int n = std::max(1, static_cast<int>(std::hypot(dx, dy) / spacing));
        for (int k = 0; k < n && out.count < kMaxPath - 1; ++k) {
            out.x[out.count] = static_cast<float>(in.x[i] + dx * k / n);
            out.y[out.count] = static_cast<float>(in.y[i] + dy * k / n);
            ++out.count;
        }
    }
    out.x[out.count] = in.x[in.count - 1];
    out.y[out.count] = in.y[in.count - 1];
    ++out.count;
    return out;
}

/// The height of the cell holding (x, y); NaN if unknown or off the grid.
inline double height_at(const HeightGrid& g, double x, double y) {
    const double i = std::floor((x - g.origin_x) / g.resolution);
    const double j = std::floor((y - g.origin_y) / g.resolution);
    if (i < 0 || j < 0 || i >= g.width || j >= g.height) {
        return std::nan("");
    }
    return g.h[static_cast<int>(j) * g.width + static_cast<int>(i)];
}

struct RlTarget {
    double distance{0}, bearing{0}, to_end{0};
};

/// Where the driver aims: the point follow() would pick, in the rover's frame.
inline RlTarget rl_target(const Path& p, const Odom& s, double lookahead = kRlLookahead) {
    if (p.count <= 0) {
        return {};
    }
    const Vector2 here(s.x, s.y);
    const int k = aim_point(p, here, lookahead);
    const Vector2 aim = Vector2(p.x[k], p.y[k]) - here;
    const Vector2 end = Vector2(p.x[p.count - 1], p.y[p.count - 1]) - here;
    return {aim.norm(), wrap(std::atan2(aim.y(), aim.x()) - s.theta), end.norm()};
}

inline std::array<float, kRlObservation> rl_observation(const Pose3d& pose, const Imu3d& imu,
                                                        const Odom& s, const Path& path,
                                                        const HeightGrid& grid) {
    std::array<float, kRlObservation> o{};
    const RlTarget t = rl_target(path, s);
    const auto put = [&](int k, double v) {
        o[static_cast<std::size_t>(k)] = static_cast<float>(v);
    };
    put(0, t.distance);
    put(1, std::sin(t.bearing));
    put(2, std::cos(t.bearing));
    put(3, std::min(t.to_end, kRlMaxToEnd));
    put(4, pose.roll);
    put(5, pose.pitch);
    put(6, imu.gyro[0]);
    put(7, imu.gyro[1]);
    put(8, imu.gyro[2]);
    put(9, s.speed);
    put(10, s.turn_rate);
    const double own = height_at(grid, s.x, s.y);
    if (std::isnan(own)) {
        return o; // nothing known under the rover: every height 0
    }
    const double c = std::cos(s.theta);
    const double sn = std::sin(s.theta);
    for (int r = 0; r < kRlPatch; ++r) {
        for (int col = 0; col < kRlPatch; ++col) {
            const double ahead = -kRlPatchStep + kRlPatchStep * r;
            const double left = 1.0 - kRlPatchStep * col;
            const double h =
                height_at(grid, s.x + ahead * c - left * sn, s.y + ahead * sn + left * c);
            put(11 + kRlPatch * r + col, std::isnan(h) ? 0.0 : std::clamp(h - own, -1.0, 1.0));
        }
    }
    return o;
}
