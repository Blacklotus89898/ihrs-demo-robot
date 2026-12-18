# Mapping and planning on hills Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** The 3D rover drives its route on the hills by itself: it maps the ground (from the
truth or from its lidar), the four planners plan around what is too steep, the arbiter weighs
length against climbing, and the controller slows on slopes and stops before tipping.

**Architecture:** `elevation_mapper` fuses `/points` into an `ihrs::algo` `ElevationMap` and
publishes `/elevation`. `terrain_map --source truth|sensors` runs `traversability()` on one of the
two height maps and publishes `/terrain`. The existing planners, arbiter, controller and goal
planner take `--3d` and read `/terrain` and `/pose3d`; the `Terrain` they plan on gains heights,
slopes and the robot's radius, so the 2D path stays as it is.

**Tech Stack:** C++20, InHouseROS v0.10.0 (`perception::ElevationMap`, `traversability`),
MuJoCo via `sim3d`.

**Spec:** InHouseROS `docs/design/rover-3d-terrain.md`, "Demo: mapping and planning on terrain
(PR 3)". The PR 4 test of driving in both map modes moves here: it is what proves this PR.

## Global Constraints

- `/terrain` is a new `TerrainMap` message; `/map` and `Map` are unchanged.
- Defaults: max slope 25° (0.4363 rad), max step 0.15 m, footprint 0.3 m, tip limit 30°.
- Unknown cells count as free when planning.
- The 2D demo behaves as before: `ctest` robot, drive, teleop, replay pass unchanged.
- `Path` and `Decision` gain fields (climb, steepest); in 2D they stay 0 and costs are unchanged.
  Bags recorded before this PR no longer play into these topics (sizes differ): acceptable.
- Lines ≤ 100 columns in new code; no new warnings.

## Review Focus

- `sensors` mode at start: the map is almost all unknown, so the first paths run straight at the
  ridge; they must change as the ridge is seen, and the rover must not drive into it. Test in
  Task 4 (drive3d_route.sh, sensors mode: max pitch < 30°, waypoint 1 reached).
- No path at all (goal inside a blocked area, or not yet reachable): planners publish count 0,
  the controller falls back to `drive_to`; it must not tip. Test in Task 3 (unit: `follow`/
  `drive_to` unchanged; `slow_down` returns 0 past the tip limit).
- A `/terrain` with a different size than 160 × 160 must not be read out of bounds: `terrain_of`
  uses the message's width and height, capped at the array size. Test in Task 2.
- Heights NaN (unknown) along a path: climb ignores those samples instead of becoming NaN, and
  the cost stays finite. Test in Task 2.
- The rover starts on a slope cell that looks blocked in a coarse map: the start bubble (0.6 m)
  keeps it free. Test in Task 2.

---

### Task 1: `elevation_mapper` and `terrain_map`

**Files:**
- Modify: `src/messages.hpp` (add `TerrainMap`)
- Create: `src/terrain_mapping.hpp` (no messaging), `src/elevation_mapper.cpp`,
  `src/terrain_map.cpp`
- Modify: `CMakeLists.txt` (both programs link `ihrs::bridge ihrs::algo`; built always, they
  need no MuJoCo)
- Test: `tests/test_robot.cpp`

**Interfaces:**
- Produces:
  ```cpp
  inline constexpr std::uint8_t kCellBlocked = 254;   // kUnknown (255) already exists
  struct TerrainMap {
      double time{0};
      double origin_x{-8}, origin_y{-8}, resolution{0.1};
      std::int32_t width{kElevationCells}, height{kElevationCells};
      float h[kElevationCells * kElevationCells]{};          // m; NaN: unknown
      float slope[kElevationCells * kElevationCells]{};      // rad; NaN: unknown
      std::uint8_t cost[kElevationCells * kElevationCells]{}; // 0..100, kCellBlocked, kUnknown
  };
  // terrain_mapping.hpp
  ihrs::algo::perception::ElevationMap make_elevation_map();   // 160 x 160, 0.1 m, (-8, -8)
  void add_points(ElevationMap&, const Points&);               // skips NaN points
  Elevation to_elevation(const ElevationMap&, double time);
  TerrainMap to_terrain(const Elevation&);                     // traversability() inside
  ```
- `elevation_mapper`: `/points` → `/elevation` every 5th scan (2 Hz simulated).
- `terrain_map --source truth|sensors`: `/elevation_true` or `/elevation` (Start::Latest) →
  `/terrain` on each new input. Bad or missing argument: usage, exit 2.

- [x] **Step 1: failing tests** in `test_robot.cpp` (no MuJoCo):
  - mapper: an `Elevation` from `world_height` → `to_terrain` → cell at the ridge (3.0, 0.0)
    is `kCellBlocked`; cell at (0, 0) cost < 50; an unknown (NaN) cell is `kUnknown`.
  - `add_points` with one NaN point and one point at (1.05, 1.05, 0.4) → only that cell known,
    height 0.4.
- [x] **Step 2:** build → fails (no header).
- [x] **Step 3:** implement; cost = `round(100 · traversability cost)`.
- [x] **Step 4:** tests pass; run `sim3d`, `elevation_mapper`, `terrain_map --source sensors`
  for 3 s: `ihrs topic list` shows `/elevation` and `/terrain` alive.
- [x] **Step 5: Commit** `feat: map the hills from the lidar, and what can be driven`.

### Task 2: Planning on terrain

**Files:**
- Modify: `src/planning.hpp`, `src/messages.hpp` (`Path`: `float climb, steepest;`
  `Decision`: `float climb[kPlanners], steepest[kPlanners];`)
- Modify: `src/path_planner.cpp`, `src/arbiter.cpp` (`--3d`)
- Test: `tests/test_robot.cpp`

**Interfaces:**
- Consumes: `TerrainMap` (Task 1).
- Produces:
  ```cpp
  struct Body { double radius, margin, start_bubble; };
  inline constexpr Body kRoomRobot{0.15, 0.12, 0.3};   // today's values
  inline constexpr Body kRover{0.4, 0.15, 0.6};
  struct Tuning { int prm_samples; double prm_radius, rrt_step; int rrt_iterations;
                  double rrtstar_step; int rrtstar_iterations; double rrtstar_rewire,
                  edge_resolution; };
  inline constexpr Tuning kRoomTuning{400, 0.8, 0.25, 5000, 0.25, 1200, 0.6, 0.02};
  inline constexpr Tuning kHillsTuning{900, 2.0, 0.5, 8000, 0.5, 2000, 1.5, 0.05};
  // Terrain gains: Body body; std::vector<float> height, slope; (empty in 2D)
  Terrain terrain_of(const Map&);                      // as today, body kRoomRobot
  Terrain terrain_of(const TerrainMap&);               // blocked cells grown by kRover
  std::vector<Vector2> run_planner(PlannerId, const Terrain&, const Vector2& start,
                                   const Vector2& goal, std::uint32_t seed, const Tuning&);
  // to_message also fills climb (sum of rises along the path, m) and steepest (rad)
  ```
  `cost_of` adds `3.0 · climb + 4.0 · max(0, steepest − 15°)`.
- `path_planner <algo> [--3d]`, `arbiter [--3d]` (arbiter: only the report prints climb).

- [x] **Step 1: failing tests:**
  - `terrain_of(TerrainMap)` from the true map: ridge cell (3, 0) blocked; start (0, 0) free in
    `space_of` (bubble); a 170-wide message is read as at most 160 × 160.
  - A* from (0,0) to (6,0) with `kHillsTuning` finds a path whose every point has y > 2.0 near
    x = 3 (goes around the ridge's end), length between 10 and 18 m.
  - `to_message` climb: a straight path over a hill of 0.5 m has climb ≈ 0.5 (± 0.1); a path
    through NaN heights has finite climb.
  - `cost_of` of a 2D path (climb 0) is unchanged from before.
- [x] **Step 2:** fails to compile. **Step 3:** implement. **Step 4:** pass, and the 2D tests
  print the same lengths as before.
- [x] **Step 5: Commit** `feat: the planners and the arbiter work on the hills`.

### Task 3: Controller and route on hills

**Files:**
- Modify: `src/controller.cpp`, `src/planner.cpp`, `src/robot.hpp`, `src/planning.hpp`
- Test: `tests/test_robot.cpp`

**Interfaces:**
- Produces: `Route(points, arrived = 0.15)`; `planner [laps] [--3d]` uses `kTerrainRoute` and
  arrived 0.4; `double slow_down(double roll, double pitch)` in `planning.hpp`: 1 below 10°,
  linear to 0.3 at 25°, 0 at or past 30°; `follow(path, odom, lookahead = 0.35)`, 3D uses 0.8.
  `controller [--3d]` reads `/pose3d`, scales speed and turn by `slow_down`, prints
  `controller: tipping, stopped` once when it reaches 0.
- [x] **Step 1: failing tests:** `slow_down(0,0) == 1`, `slow_down(0, 20°) ∈ (0.3, 1)`,
  `slow_down(31°, 0) == 0`; `Route` with arrived 0.4 advances at 0.3 m, not at 0.5 m.
- [x] **Steps 2–4:** fail, implement, pass.
- [x] **Step 5: Commit** `feat: the rover slows on slopes and stops before tipping`.

### Task 4: Drive the route, both map modes

**Files:**
- Create: `tests/drive3d_route.sh <bin> truth|sensors` (registered as two tests when `sim3d`
  is built); `run3d.sh` (starts `sim3d [--view]`, mux, controller, planner, mapper programs,
  four path planners and arbiter with `--3d`; `MAP=truth|sensors`, default sensors)
- Modify: `README.md` (how the rover decides on hills; `run3d.sh`)

- [x] **Step 1: write the test:** start the 3D stack at ×4; within 60 real s waypoint 1 is
  reached (planner prints `next: waypoint 2`); sample `/pose3d` every 0.5 s: |roll| and |pitch|
  stay below 30°; while passing x = 3, y > 2.0 (it went around the ridge); `ihrs topic list`
  shows `/terrain`, `/path`, `/decision` alive; no segment left after.
- [x] **Step 2:** run both modes; tune `kHillsTuning`, costs or the controller until they pass
  three times in a row each.
- [x] **Step 3:** full `ctest` (2D unchanged), `-DIHRS_DEMO_MUJOCO=OFF` build + ctest.
- [x] **Step 4: Commit** `test: the rover drives around the ridge, from truth and from its lidar`
  and `docs: planning on hills`; push, PR, CI; ask the user before merging.

## Rulings made while building

- Terrain layers are `heights`/`slopes`: `height` was already the number of rows.
- `run_planner` takes a `Tuning` defaulting to the room's; `space_of` takes the edge step.
- The arbiter has no `--3d`: it always copies climb and steepest, and prints them when the
  path has height data.
- The controller on the hills waits for `/pose3d`, and without a fresh path it stops and waits
  (`autopilot()`): in a slow sanitizer build, driving straight at the goal tipped the rover on
  the ridge. A goal no planner can reach leaves the rover parked.
- A `TerrainMap` or `Elevation` claiming more than 160 x 160 cells is read as 160 x 160
  (UBSan found reads past the arrays).
- `terrain_map` is destroyed before its context (`static` crashed on exit; `drive3d.sh` now
  checks that the mappers exit cleanly).
- `run3d.sh` (with `MAP` and `VIEW`) instead of `run.sh --3d`; `drive3d_route.sh` takes
  `SPEED` and `LOGS`. Only the first leg is tested.
