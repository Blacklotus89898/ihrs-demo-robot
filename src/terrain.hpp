#pragma once

// The hills the 3D rover drives on, as plain functions: the simulator turns them into a MuJoCo
// height field, and tests can check them without MuJoCo.

#include <algorithm>
#include <cmath>
#include <vector>

inline constexpr double kTerrainSize = 16.0; // m per side, centred on (0, 0)
inline constexpr int kTerrainSamples = 161;  // height-field samples per side: 0.1 m apart
inline constexpr double kTerrainTop = 3.0;   // m; every height is below
inline constexpr double kRidgeX = 3.0;       // the ridge runs along y at this x

/// The route: the first leg crosses the ridge, the far leg passes where it has ended.
inline constexpr double kTerrainRoute[4][2] = {{0, 0}, {6, 0}, {6, 5}, {0, 5}};

/// A rock: a half ellipsoid on the ground.
struct Rock {
    double x, y, radius, height;
};

inline std::vector<Rock> terrain_rocks() {
    return {{1.5, -1.5, 0.25, 0.3}, {4.5, 2.0, 0.3, 0.4}, {-2.0, 2.0, 0.2, 0.25},
            {2.0, 6.5, 0.3, 0.35}};
}

/// Ground height without the rocks, in metres, always >= 0.
/// A loose rock for the arm to collect: not part of the ground or of the true height map.
struct SampleRock {
    double x, y;  // where it is dropped
    double size;  // m across
    double mass;  // kg
    unsigned seed; // for its shape
};

/// Six, beside the route, on gentle ground.
inline std::vector<SampleRock> sample_rocks() {
    return {{0.8, -1.0, 0.08, 0.4, 1},  {4.5, -1.0, 0.10, 0.6, 2}, {7.0, 1.5, 0.06, 0.2, 3},
            {7.1, 3.5, 0.12, 0.8, 4},   {-1.0, 3.0, 0.09, 0.5, 5}, {-1.0, 1.2, 0.07, 0.3, 6}};
}

inline double terrain_height(double x, double y) {
    struct Hill {
        double x, y, height, width;
    };
    static constexpr Hill kHills[] = {{-4.0, 2.5, 0.9, 1.6},
                                      {-1.0, -5.0, 1.1, 1.7},
                                      {-5.0, -5.0, 0.7, 1.3},
                                      {2.5, 7.5, 0.8, 1.4}};
    double h = 0.15 + 0.15 * std::sin(0.7 * x) * std::cos(0.5 * y); // gentle rolling
    for (const Hill& hill : kHills) {
        const double d2 = (x - hill.x) * (x - hill.x) + (y - hill.y) * (y - hill.y);
        h += hill.height * std::exp(-d2 / (2 * hill.width * hill.width));
    }
    // The ridge: steep across x, and it ends between y = 2.5 and 3.5.
    const double t = std::clamp(y - 2.5, 0.0, 1.0);
    const double fade = 1 - t * t * (3 - 2 * t);
    const double u = (x - kRidgeX) / 0.35;
    return h + 1.2 * fade * std::exp(-u * u);
}

/// Ground height with the rocks on it: what a perfect map would hold.
inline double world_height(double x, double y) {
    double h = terrain_height(x, y);
    for (const Rock& r : terrain_rocks()) {
        const double d2 = ((x - r.x) * (x - r.x) + (y - r.y) * (y - r.y)) / (r.radius * r.radius);
        if (d2 < 1) {
            h = std::max(h, terrain_height(r.x, r.y) + r.height * std::sqrt(1 - d2));
        }
    }
    return h;
}

/// Slope of the ground (without rocks) in radians, from differences 0.1 m apart.
inline double terrain_slope(double x, double y) {
    const double e = 0.05;
    const double dx = (terrain_height(x + e, y) - terrain_height(x - e, y)) / (2 * e);
    const double dy = (terrain_height(x, y + e) - terrain_height(x, y - e)) / (2 * e);
    return std::atan(std::hypot(dx, dy));
}

/// The height field, row by row from -y; sample (i, j) is at x = -8 + 0.1 i, y = -8 + 0.1 j.
inline std::vector<float> terrain_samples() {
    std::vector<float> s(static_cast<std::size_t>(kTerrainSamples * kTerrainSamples));
    const double step = kTerrainSize / (kTerrainSamples - 1);
    for (int j = 0; j < kTerrainSamples; ++j) {
        for (int i = 0; i < kTerrainSamples; ++i) {
            s[static_cast<std::size_t>(j * kTerrainSamples + i)] = static_cast<float>(
                terrain_height(-kTerrainSize / 2 + step * i, -kTerrainSize / 2 + step * j));
        }
    }
    return s;
}
