#pragma once

// The terrain as a picture for viewer3d, without SDL: one ARGB pixel per cell, north up.

#include "messages.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <vector>

inline constexpr std::uint32_t kUnknownPixel = 0xFF2A2C34; // never seen: grey

inline std::uint32_t argb(int r, int g, int b) {
    const auto c = [](int v) { return static_cast<std::uint32_t>(std::clamp(v, 0, 255)); };
    return 0xFF000000U | c(r) << 16 | c(g) << 8 | c(b);
}

/// Low ground dark green, high ground pale sand, on the same scale in both panes (-0.2 to
/// 2 m). Costly cells are tinted orange; blocked ones are hatched red.
inline std::uint32_t cell_pixel(float height, std::uint8_t cost, int i, int j) {
    if (cost == kUnknown || std::isnan(height)) {
        return kUnknownPixel;
    }
    if (cost == kCellBlocked) {
        return (i + j) % 4 < 2 ? argb(215, 70, 60) : argb(120, 40, 36);
    }
    const double t = std::clamp((height + 0.2) / 2.2, 0.0, 1.0);
    const double tint = std::min(cost, std::uint8_t{100}) / 100.0 * 0.5;
    const double r = 40 + 170 * t;
    const double g = 72 + 125 * t;
    const double b = 52 + 100 * t;
    return argb(static_cast<int>(r + (230 - r) * tint), static_cast<int>(g + (150 - g) * tint),
                static_cast<int>(b + (40 - b) * tint));
}

/// The whole map, row 0 being its north edge (as a screen shows it).
inline void terrain_pixels(const TerrainMap& m, std::vector<std::uint32_t>& out) {
    const int width = std::clamp(m.width, 0, kElevationCells);
    const int height = std::clamp(m.height, 0, kElevationCells);
    out.assign(static_cast<std::size_t>(width * height), kUnknownPixel);
    for (int j = 0; j < height; ++j) {
        for (int i = 0; i < width; ++i) {
            const int k = j * width + i;
            out[static_cast<std::size_t>((height - 1 - j) * width + i)] =
                cell_pixel(m.h[k], m.cost[k], i, j);
        }
    }
}
