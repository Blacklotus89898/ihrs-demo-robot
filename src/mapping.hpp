#pragma once

// Turns lidar scans into a map, without any messaging.

#include "messages.hpp"

#include <ihrs/algo/perception/occupancy_grid.hpp>

#include <algorithm>
#include <cmath>
#include <numbers>
#include <vector>

using ihrs::algo::perception::OccupancyGrid;

/// The grid the mapper fills: the 4 m x 4 m the viewer shows.
inline OccupancyGrid make_grid() {
    return OccupancyGrid(kMapCells, kMapCells, kMapResolution, ihrs::algo::Vector2(-1.0, -1.0));
}

/// Adds every beam of `scan`: a hit marks its end, a miss only clears.
inline void add_scan(OccupancyGrid& grid, const Scan& scan) {
    std::vector<ihrs::algo::Vector2> hits;
    std::vector<ihrs::algo::Vector2> misses;
    for (int i = 0; i < kBeams; ++i) {
        const double angle = scan.theta + i * 2 * std::numbers::pi / kBeams;
        const double r = scan.range[i];
        const ihrs::algo::Vector2 end(scan.x + r * std::cos(angle), scan.y + r * std::sin(angle));
        (r >= kLidarRange ? misses : hits).push_back(end);
    }
    grid.update(ihrs::algo::Pose2D(scan.x, scan.y, scan.theta), hits, misses);
}

/// The grid as a message.
inline Map to_map(const OccupancyGrid& grid, double time) {
    Map m{time, grid.getOrigin().x(), grid.getOrigin().y(), grid.getResolution(),
          grid.getWidth(), grid.getHeight(), {}};
    const std::vector<double>& log_odds = grid.getData();
    for (std::size_t i = 0; i < std::min(log_odds.size(), std::size(m.cell)); ++i) {
        const double p = 1 - 1 / (1 + std::exp(log_odds[i]));
        m.cell[i] = log_odds[i] == 0 ? kUnknown : static_cast<std::uint8_t>(std::lround(100 * p));
    }
    return m;
}

/// The cell of `m` at a world position, or kUnknown outside it.
inline std::uint8_t cell_at(const Map& m, double x, double y) {
    const auto i = static_cast<int>(std::floor((x - m.origin_x) / m.resolution));
    const auto j = static_cast<int>(std::floor((y - m.origin_y) / m.resolution));
    if (i < 0 || j < 0 || i >= m.width || j >= m.height) {
        return kUnknown;
    }
    return m.cell[j * m.width + i];
}
