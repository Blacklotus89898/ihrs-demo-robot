#pragma once

// What the programs send each other. Units: metres, radians, seconds.

struct Imu {
    double time{0};
    double accel_x{0};
    double gyro_z{0};
};

struct Odom {
    double time{0};
    double x{0}, y{0}, theta{0};
    double speed{0}, turn_rate{0};
};

struct Twist {
    double speed{0}, turn_rate{0};
};

struct Goal {
    double x{0}, y{0};
    int waypoint{0}; // index in the route
    int lap{0};      // laps completed
};

#include <cstdint>

inline constexpr int kBeams = 360;          // one per degree, counter-clockwise from ahead
inline constexpr double kLidarRange = 4.0;  // m; a beam this long hit nothing

/// One turn of the lidar, with the pose it was taken from.
struct Scan {
    double time{0};
    double x{0}, y{0}, theta{0};
    float range[kBeams]{};
};

inline constexpr int kMapCells = 80;        // per side
inline constexpr double kMapResolution = 0.05; // m per cell: 4 m x 4 m
inline constexpr std::uint8_t kUnknown = 255;

/// What the mapper believes: per cell, the chance of an obstacle in percent, or kUnknown.
/// Cell (i, j) covers x in [origin_x + i * resolution, ...), row j in y.
struct Map {
    double time{0};
    double origin_x{0}, origin_y{0}, resolution{0};
    std::int32_t width{0}, height{0};
    std::uint8_t cell[kMapCells * kMapCells]{};
};
