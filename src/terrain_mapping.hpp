#pragma once

// Turns lidar points into heights, and heights into what the rover can drive, without any
// messaging.

#include "messages.hpp"
#include "terrain.hpp"

#include <ihrs/algo/perception/elevation_map.hpp>
#include <ihrs/algo/perception/traversability.hpp>

#include <algorithm>
#include <cmath>
#include <limits>
#include <memory>
#include <vector>

namespace perception = ihrs::algo::perception;

/// The grid both height maps use: 16 m x 16 m at 0.1 m, centred on the origin.
inline perception::ElevationMap make_elevation_map() {
    const Elevation layout{};
    return {layout.width, layout.height, layout.resolution,
            ihrs::algo::Vector2(layout.origin_x, layout.origin_y)};
}

/// Points closer than this to the lidar, horizontally, are on the rover: rocks in its bin or
/// its gripper. The lowest ring meets flat ground 1.4 m out.
inline constexpr double kOwnLoadRange = 1.0; // m

/// Adds one lidar turn; misses (NaN) and the rover's own load are skipped.
inline void add_points(perception::ElevationMap& map, const Points& p,
                       double min_range = kOwnLoadRange) {
    std::vector<ihrs::algo::Vector3> hits;
    hits.reserve(kLidarPoints);
    for (int k = 0; k < kLidarPoints; ++k) {
        if (!std::isnan(p.px[k]) && std::hypot(p.px[k] - p.x, p.py[k] - p.y) >= min_range) {
            hits.emplace_back(p.px[k], p.py[k], p.pz[k]);
        }
    }
    map.addPoints(ihrs::algo::Vector3(p.x, p.y, p.z), hits);
}

inline Elevation to_elevation(const perception::ElevationMap& map, double time) {
    Elevation e{};
    e.time = time;
    const std::vector<double>& h = map.getHeights();
    for (std::size_t k = 0; k < std::min(h.size(), std::size(e.h)); ++k) {
        e.h[k] = static_cast<float>(h[k]);
    }
    return e;
}

/// Slope, step and cost of every cell of a height map, with the default limits: 25 degrees,
/// 0.15 m steps. A message claiming more than 160 x 160 cells is read as 160 x 160.
inline TerrainMap to_terrain(const Elevation& e) {
    const int width = std::clamp(e.width, 0, kElevationCells);
    const int height = std::clamp(e.height, 0, kElevationCells);
    perception::ElevationMap map(std::max(width, 1), std::max(height, 1), e.resolution,
                                 ihrs::algo::Vector2(e.origin_x, e.origin_y));
    std::vector<double> heights(static_cast<std::size_t>(map.getWidth() * map.getHeight()),
                                std::numeric_limits<double>::quiet_NaN());
    for (int j = 0; j < height; ++j) {
        for (int i = 0; i < width; ++i) {
            heights[static_cast<std::size_t>(j * width + i)] = e.h[j * width + i];
        }
    }
    map.setHeights(heights);
    const perception::TraversabilityMap t = perception::traversability(map);

    TerrainMap m{};
    m.time = e.time;
    m.origin_x = e.origin_x;
    m.origin_y = e.origin_y;
    m.resolution = e.resolution;
    m.width = width;
    m.height = height;
    for (int k = 0; k < width * height; ++k) {
        const auto c = static_cast<std::size_t>(k);
        m.h[k] = static_cast<float>(heights[c]);
        m.slope[k] = static_cast<float>(t.slope[c]);
        m.cost[k] = std::isnan(t.cost[c]) ? kUnknown
                    : t.blocked[c] != 0   ? kCellBlocked
                                          : static_cast<std::uint8_t>(std::lround(100 * t.cost[c]));
    }
    return m;
}

/// The true height map, rocks included, at the centres of the published cells.
inline std::unique_ptr<Elevation> true_elevation(const Ground& ground) {
    auto e = std::make_unique<Elevation>();
    for (int j = 0; j < e->height; ++j) {
        for (int i = 0; i < e->width; ++i) {
            const double x = e->origin_x + (i + 0.5) * e->resolution;
            const double y = e->origin_y + (j + 0.5) * e->resolution;
            e->h[j * e->width + i] = static_cast<float>(ground.height_with_rocks(x, y));
        }
    }
    return e;
}
