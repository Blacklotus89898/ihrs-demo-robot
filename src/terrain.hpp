#pragma once

// The hills the 3D rover drives on, as plain functions: the simulator turns them into a MuJoCo
// height field, and tests can check them without MuJoCo.

#include <algorithm>
#include <cmath>
#include <numbers>
#include <random>
#include <stdexcept>
#include <string>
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

/// A hill: a Gaussian bump.
struct Hill {
    double x, y, height, width;
};

/// The ground the 3D rover drives on: gentle rolling, hills, the ridge across the first leg
/// and the terrain rocks. make_ground(seed) builds one; seed 0 is the demo's world.
struct Ground {
    std::vector<Hill> hills;
    double ridge_height{1.2}; // m, at its top
    double ridge_end{3.5};    // y where it has faded out, over the metre before
    std::vector<Rock> rocks;

    /// Ground height without the rocks, in metres, always >= 0.
    [[nodiscard]] double height(double x, double y) const {
        double h = 0.15 + 0.15 * std::sin(0.7 * x) * std::cos(0.5 * y); // gentle rolling
        for (const Hill& hill : hills) {
            const double d2 = (x - hill.x) * (x - hill.x) + (y - hill.y) * (y - hill.y);
            h += hill.height * std::exp(-d2 / (2 * hill.width * hill.width));
        }
        // The ridge: steep across x, fading out over the metre before ridge_end.
        const double t = std::clamp(y - (ridge_end - 1), 0.0, 1.0);
        const double fade = 1 - t * t * (3 - 2 * t);
        const double u = (x - kRidgeX) / 0.35;
        return h + ridge_height * fade * std::exp(-u * u);
    }

    /// Ground height with the rocks on it: what a perfect map would hold.
    [[nodiscard]] double height_with_rocks(double x, double y) const {
        double h = height(x, y);
        for (const Rock& r : rocks) {
            const double d2 =
                ((x - r.x) * (x - r.x) + (y - r.y) * (y - r.y)) / (r.radius * r.radius);
            if (d2 < 1) {
                h = std::max(h, height(r.x, r.y) + r.height * std::sqrt(1 - d2));
            }
        }
        return h;
    }

    /// Slope of the ground (without rocks) in radians, from differences 0.1 m apart.
    [[nodiscard]] double slope(double x, double y) const {
        const double e = 0.05;
        const double dx = (height(x + e, y) - height(x - e, y)) / (2 * e);
        const double dy = (height(x, y + e) - height(x, y - e)) / (2 * e);
        return std::atan(std::hypot(dx, dy));
    }

    /// The height field, row by row from -y; sample (i, j) is at x = -8 + 0.1 i, y = -8 + 0.1 j.
    [[nodiscard]] std::vector<float> samples() const {
        std::vector<float> s(static_cast<std::size_t>(kTerrainSamples * kTerrainSamples));
        const double step = kTerrainSize / (kTerrainSamples - 1);
        for (int j = 0; j < kTerrainSamples; ++j) {
            for (int i = 0; i < kTerrainSamples; ++i) {
                s[static_cast<std::size_t>(j * kTerrainSamples + i)] = static_cast<float>(
                    height(-kTerrainSize / 2 + step * i, -kTerrainSize / 2 + step * j));
            }
        }
        return s;
    }

    /// Whether the rover can do its route here: gentle ground within 1 m of each corner, no
    /// hill centred within 1.5 m of one, no rock within 0.6 m of a leg or 0.5 m of a sample
    /// rock, no rock's edge within 0.8 m of a corner (the planners keep the rover 0.55 m off
    /// rocks: a corner must not be inside that margin), the far leg (y = 5) below 25 degrees,
    /// and every height under kTerrainTop.
    [[nodiscard]] bool drivable() const {
        const double degree = std::numbers::pi / 180;
        for (const auto& p : kTerrainRoute) {
            for (double dy = -1; dy <= 1; dy += 0.1) {
                for (double dx = -1; dx <= 1; dx += 0.1) {
                    if (std::hypot(dx, dy) <= 1 && slope(p[0] + dx, p[1] + dy) >= 10 * degree) {
                        return false;
                    }
                }
            }
            for (const Hill& hill : hills) {
                if (std::hypot(hill.x - p[0], hill.y - p[1]) < 1.5) {
                    return false;
                }
            }
            for (const Rock& r : rocks) {
                if (std::hypot(r.x - p[0], r.y - p[1]) - r.radius < 0.8) {
                    return false;
                }
            }
        }
        for (const Rock& r : rocks) {
            for (int k = 0; k < 4; ++k) {
                const auto& a = kTerrainRoute[k];
                const auto& b = kTerrainRoute[(k + 1) % 4];
                if (distance_to_leg(r.x, r.y, a[0], a[1], b[0], b[1]) < 0.6) {
                    return false;
                }
            }
            for (const SampleRock& s : sample_rocks()) {
                if (std::hypot(r.x - s.x, r.y - s.y) < 0.5) {
                    return false;
                }
            }
        }
        for (double x = 0; x <= 6; x += 0.05) {
            if (slope(x, 5) >= 25 * degree) {
                return false;
            }
        }
        const double half = kTerrainSize / 2;
        for (double y = -half; y <= half; y += 0.1) {
            for (double x = -half; x <= half; x += 0.1) {
                if (height_with_rocks(x, y) >= kTerrainTop) {
                    return false;
                }
            }
        }
        return true;
    }

private:
    static double distance_to_leg(double x, double y, double ax, double ay, double bx,
                                  double by) {
        const double lx = bx - ax;
        const double ly = by - ay;
        const double t =
            std::clamp(((x - ax) * lx + (y - ay) * ly) / (lx * lx + ly * ly), 0.0, 1.0);
        return std::hypot(x - (ax + t * lx), y - (ay + t * ly));
    }
};

/// The world of a seed; the same seed gives the same world (with the same standard library:
/// its distributions are not portable). Seed 0 is the demo's world. Throws if no drivable
/// world turns up in 1000 draws.
inline Ground make_ground(unsigned seed) {
    if (seed == 0) {
        return {{{-4.0, 2.5, 0.9, 1.6}, {-1.0, -5.0, 1.1, 1.7}, {-5.0, -5.0, 0.7, 1.3},
                 {2.5, 7.5, 0.8, 1.4}},
                1.2,
                3.5,
                {{1.5, -1.5, 0.25, 0.3}, {4.5, 2.0, 0.3, 0.4}, {-2.0, 2.0, 0.2, 0.25},
                 {2.0, 6.5, 0.3, 0.35}}};
    }
    std::mt19937 random(seed);
    const auto uniform = [&random](double low, double high) {
        return std::uniform_real_distribution<double>(low, high)(random);
    };
    const auto count = [&random](int low, int high) {
        return std::uniform_int_distribution<int>(low, high)(random);
    };
    const double reach = kTerrainSize / 2 - 1; // centres stay a metre inside the field
    for (int tries = 0; tries < 1000; ++tries) {
        Ground world;
        world.hills.resize(static_cast<std::size_t>(count(3, 6)));
        for (Hill& hill : world.hills) {
            hill = {uniform(-reach, reach), uniform(-reach, reach), uniform(0.4, 1.2),
                    uniform(1.0, 2.0)};
        }
        world.ridge_height = uniform(0.8, 1.4);
        world.ridge_end = uniform(2.5, 4.0);
        world.rocks.resize(static_cast<std::size_t>(count(3, 6)));
        for (Rock& rock : world.rocks) {
            rock = {uniform(-reach, reach), uniform(-reach, reach), uniform(0.2, 0.3),
                    uniform(0.25, 0.4)};
        }
        if (world.drivable()) {
            return world;
        }
    }
    throw std::runtime_error("no drivable world for seed " + std::to_string(seed));
}

/// The demo's world (seed 0), built once.
inline const Ground& default_ground() {
    static const Ground world = make_ground(0);
    return world;
}

inline std::vector<Rock> terrain_rocks() { return default_ground().rocks; }

/// Ground height of the demo's world without the rocks, in metres, always >= 0.
inline double terrain_height(double x, double y) { return default_ground().height(x, y); }

/// Ground height of the demo's world with the rocks on it.
inline double world_height(double x, double y) {
    return default_ground().height_with_rocks(x, y);
}

/// Slope of the demo's ground (without rocks) in radians.
inline double terrain_slope(double x, double y) { return default_ground().slope(x, y); }

/// The demo's height field (see Ground::samples).
inline std::vector<float> terrain_samples() { return default_ground().samples(); }
