#pragma once

// What the programs send each other. Units: metres, radians, seconds.

#include <cstdint>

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

/// Simulated time, published by the simulator at every update, also while paused.
struct SimClock {
    double time{0};  // s since the simulator started
    double speed{1}; // simulated seconds per real second; 0: paused
};

/// How fast the simulator should run: 1 is real time, 0 pauses it.
struct SimSpeed {
    double speed{1};
};

struct Twist {
    double speed{0}, turn_rate{0};
};

struct Goal {
    double x{0}, y{0};
    int waypoint{0}; // index in the route
    int lap{0};      // laps completed
};

/// A side trip off the route, asked of the planner (the collector drives to a rock with it).
struct Detour {
    double x{0}, y{0};
    std::int32_t id{0};     // a new id is a new trip
    std::int32_t active{0}; // 0: back to the route
};

/// How close to its goal the rover stops and holds, in m. The route moves on at 0.4 m, so
/// only a detour's goal is ever held.
inline constexpr double kHoldDistance = 0.15;

/// Detour goals count from here, so that they never match a route waypoint.
inline constexpr int kDetourWaypoint = 1000;

/// The goal the planner publishes for a detour.
inline Goal detour_goal(const Detour& d, int lap) {
    return {d.x, d.y, kDetourWaypoint + d.id, lap};
}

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

/// The planners, in the order of the arrays below.
enum PlannerId : std::int32_t { kAStar, kPrm, kRrt, kRrtStar, kPlanners };
inline constexpr const char* kPlannerNames[kPlanners] = {"A*", "PRM", "RRT", "RRT*"};
inline constexpr const char* kPlannerTopics[kPlanners] = {"/path_astar", "/path_prm",
                                                          "/path_rrt", "/path_rrtstar"};

inline constexpr int kMaxPath = 128;

/// A planner's way to a goal, with what it measured about it. count == 0: no path found.
struct Path {
    double time{0};          // odometry time it was planned at
    std::int32_t planner{0}; // PlannerId
    std::int32_t waypoint{0};
    std::int32_t count{0};
    float compute_ms{0};
    float length{0};    // m
    float clearance{0}; // m from the robot's edge to the nearest obstacle in the map
    float turning{0};   // rad, all turns added up
    float x[kMaxPath]{}, y[kMaxPath]{};
    float climb{0};    // m gained along the path, uphill parts only; 0 in 2D
    float steepest{0}; // rad, the steepest slope crossed; 0 in 2D
};

/// What the arbiter chose, and why. Lower cost is better.
struct Decision {
    double time{0};
    std::int32_t waypoint{0};
    std::int32_t winner{-1}; // PlannerId, or -1: no path, drive straight at the goal
    std::int32_t has_path[kPlanners]{};
    float cost[kPlanners]{};
    float length[kPlanners]{};
    float clearance[kPlanners]{};
    float turning[kPlanners]{};
    float compute_ms[kPlanners]{};
    float climb[kPlanners]{};    // m
    float steepest[kPlanners]{}; // rad
};

// The 3D rover (sim3d).

/// Where the rover is, in 3D.
struct Pose3d {
    double time{0};
    double x{0}, y{0}, z{0};
    double roll{0}, pitch{0}, yaw{0};
};

/// The IMU on the rover: m/s^2 (gravity included) and rad/s, in the rover's frame.
struct Imu3d {
    double time{0};
    double accel[3]{};
    double gyro[3]{};
};

inline constexpr int kLidarRings = 16;
inline constexpr int kLidarBeams = 360;
inline constexpr int kLidarPoints = kLidarRings * kLidarBeams;
inline constexpr double kLidar3dRange = 15.0; // m

/// One turn of the 3D lidar: points in the world frame, NaN where a beam hit nothing.
/// Point k is ring k / kLidarBeams, beam k % kLidarBeams.
struct Points {
    double time{0};
    double x{0}, y{0}, z{0}, yaw{0}; // where the lidar was
    float px[kLidarPoints]{}, py[kLidarPoints]{}, pz[kLidarPoints]{};
};

inline constexpr int kElevationCells = 160;

/// A height map: cell (i, j) covers x in [origin_x + i * resolution, ...), row j in y.
/// NaN where the height is unknown.
struct Elevation {
    double time{0};
    double origin_x{-8}, origin_y{-8}, resolution{0.1};
    std::int32_t width{kElevationCells}, height{kElevationCells};
    float h[kElevationCells * kElevationCells]{};
};

inline constexpr std::uint8_t kCellBlocked = 254; // too steep or too high a step

/// What the rover can drive: per cell the height, the slope and a cost from 0 (flat) to 100,
/// or kCellBlocked, or kUnknown (never seen). Same grid as Elevation.
struct TerrainMap {
    double time{0};
    double origin_x{-8}, origin_y{-8}, resolution{0.1};
    std::int32_t width{kElevationCells}, height{kElevationCells};
    float h[kElevationCells * kElevationCells]{};           // m; NaN: unknown
    float slope[kElevationCells * kElevationCells]{};       // rad; NaN: unknown
    std::uint8_t cost[kElevationCells * kElevationCells]{};
};

// The arm on the 3D rover.

/// Targets for the arm: joint angles (rad) in the order waist, shoulder, elbow, wrist pitch,
/// wrist roll, and the gap between the fingers (m).
struct ArmCommand {
    double joint[5]{};
    double opening{0};
};

/// Where the arm is: joints (rad), the gap between the fingers (m), how hard each finger pad
/// presses (N), and the tool tip, between the fingertips, in the rover's frame (m).
struct ArmState {
    double time{0};
    double joint[5]{};
    double opening{0};
    double pad[2]{};
    double tip[3]{};
};

inline constexpr int kMaxRocks = 16;

/// A loose rock: its centre in the world frame and its size across (m); in_bin 1 when it lies
/// in the rover's bin.
struct RockInfo {
    std::int32_t id{0};
    std::int32_t in_bin{0};
    float x{0}, y{0}, z{0}, size{0};
};

struct Rocks {
    double time{0};
    std::int32_t count{0};
    RockInfo rock[kMaxRocks]{};
};

/// What the collector is doing, for the viewer and tests. state: a collector Step.
struct CollectorState {
    double time{0};
    std::int32_t state{0};
    std::int32_t target{-1}; // the rock's id, or -1
    std::int32_t tries{0};   // of the current pickup, from 1
    std::int32_t collected{0};
    std::int32_t failed{0}; // pickups given up
    std::int32_t placed{0}; // rocks carried and set down (/carry)
};

/// A /carry: pick a rock (-1 the nearest, else its id) and set it down at (x, y).
struct CarryRequest {
    double rock{-1};
    double x{0}, y{0};
};

/// What a mission is doing (src/mission.hpp). step: from 1, 0 before the first; state: a
/// MissionState; reason: a MissionReason, why the last step was skipped or the mission failed;
/// skipped: how many steps were skipped so far, no_rock: how many of them for want of a rock.
struct MissionStatus {
    double time{0};
    std::int32_t step{0}, steps{0};
    std::int32_t state{0}, reason{0};
    std::int32_t skipped{0};
    std::int32_t no_rock{0};
};

enum class MissionState : std::int32_t { Running, Paused, Done, Failed, Aborted };
/// NoRock, PickFailed and NoCollector (it stopped sending) skip a pick; TimeLimit and Tipping
/// fail the mission.
enum class MissionReason : std::int32_t {
    None, TimeLimit, Tipping, NoRock, PickFailed, NoCollector
};

/// Sent on /mission_cmd, from the terminal: ihrs topic pub /mission_cmd 1.
inline constexpr double kMissionCmdPause = 1, kMissionCmdResume = 2, kMissionCmdAbort = 3;
