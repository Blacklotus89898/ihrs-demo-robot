#pragma once

// The 3D lidar's rays, without MuJoCo: 16 rings from -15 to +15 degrees, 360 beams each.

#include "messages.hpp"

#include <cmath>
#include <limits>
#include <numbers>

/// Unit direction of a beam in the lidar's frame (x ahead, z up).
inline void lidar_ray(int ring, int beam, double out[3]) {
    const double degree = std::numbers::pi / 180;
    const double elevation = (-15 + 30.0 * ring / (kLidarRings - 1)) * degree;
    const double azimuth = 2 * std::numbers::pi * beam / kLidarBeams;
    out[0] = std::cos(elevation) * std::cos(azimuth);
    out[1] = std::cos(elevation) * std::sin(azimuth);
    out[2] = std::sin(elevation);
}

/// Where a ray from `origin` along unit `dir` hit, at `distance`; NaN if it hit nothing
/// (distance < 0), so that a miss is never taken for a wall.
inline void ray_to_point(const double origin[3], const double dir[3], double distance, float& x,
                         float& y, float& z) {
    if (!(distance >= 0)) {
        x = y = z = std::numeric_limits<float>::quiet_NaN();
        return;
    }
    x = static_cast<float>(origin[0] + distance * dir[0]);
    y = static_cast<float>(origin[1] + distance * dir[1]);
    z = static_cast<float>(origin[2] + distance * dir[2]);
}
