# Finding Rocks Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** `rock_detector --source truth|sensors` publishes `/rocks`: the loose rocks the rover
knows of, with stable ids, from the simulator's truth or from its own lidar.

**Architecture:** The tracking logic is a pure class, `RockTracker` in `src/rock_detection.hpp`.
It takes candidates from `findBumps` on `/elevation`, refines each rock's place from the raw
`/points` (0.1 m cells are too coarse to grasp from), and forgets a rock when the lidar sees
bare ground where it was. `elevation_mapper` stops mapping what the rover carries. A MuJoCo
test scans the world from poses along the route, without processes.

**Tech Stack:** C++20, InHouseROS v0.11.0 (`perception::findBumps`, `ElevationMap`), MuJoCo 4.2.

**Spec:** `~/dev/projects/InHouseROS/docs/design/rover-arm.md`, "Demo: finding rocks (PR 3)".

## Global Constraints

- `/rocks` uses the `Rocks` message. truth: `/rocks_true` minus rocks in the bin. sensors:
  `findBumps` on `/elevation`, world coordinates, ids kept by matching the last list within
  0.2 m.
- Acceptance: rocks within 3 m of the route are found, each within 5 cm of its true place.
- The build without MuJoCo keeps working; big nodes on the heap after `ctx`; segments removed on
  exit; lines ≤ 100 columns.

## Decisions this plan makes (not in the design)

- `elevation_mapper` drops points within 1.0 m (horizontally) of the lidar. They can only be
  the rover's own load (rocks in the bin or the gripper): the lowest lidar ring meets flat
  ground 1.4 m out. Without this, a carried rock leaves bumps along the track.
- A rock's place is the mean of the raw lidar points on it (points within its radius + 3 cm of
  its place, more than 2 cm above its ground), not the bump's top cell, which is up to 7 cm
  off.
- The height map never lowers a cell, so a collected rock's bump stays. The tracker forgets a
  rock after 3 scans in a row that see ground (≤ 1.5 cm above its ground) within 4 cm of its
  centre and nothing raised, and then ignores bumps within 0.2 m of that place.
- `BumpParams` for the demo: min_rise 0.03 m (the 6 cm rock stands about 4.3 cm), the rest
  default.

## Review Focus

1. The true height map (hills, ridge, the four big rocks) gives no bumps: no false rocks
   (Task 2 test).
2. A rock in the gripper or the bin never becomes a rock on the map (Task 1 test).
3. A rock seen from one side only is still within 5 cm (Task 3 sim test, first poses).
4. A picked-up rock disappears from `/rocks` and does not come back (Tasks 2 and 3).
5. More than kMaxRocks candidates: the first 16 by id are published, no overflow (Task 2).

---

### Task 1: The mapper ignores what the rover carries

**Files:** Modify `src/terrain_mapping.hpp`, `tests/test_robot.cpp`.

**Interfaces — Produces:** `inline constexpr double kOwnLoadRange = 1.0;`
`add_points(map, p, double min_range = kOwnLoadRange)` skips points closer than `min_range`
horizontally to (p.x, p.y). `elevation_mapper` uses the default.

- [ ] **Step 1: Failing test** in test_robot: a Points with the lidar at (0, 0, 0.4), one point
  at (0.5, 0, 0.3) and one at (2, 0, 0.0): after `add_points`, the cell at (0.5, 0) is unknown
  and the cell at (2, 0) is 0.0.
- [ ] **Step 2: Run** `./build/test_robot` — Expected: CHECK fails (the near cell is known).
- [ ] **Step 3: Implement.**
- [ ] **Step 4: Run** `ctest --test-dir build` — Expected: all pass (route tests included).
- [ ] **Step 5: Commit** "fix: the height map leaves out what the rover carries".

### Task 2: RockTracker

**Files:** Create `src/rock_detection.hpp`; modify `tests/test_robot.cpp`.

**Interfaces — Produces:**
- `inline const perception::BumpParams kRockBumps{0.03, 0.4, 0.3, 6};`
- `Rocks rocks_from_truth(const Rocks& truth)`: drops `in_bin`, keeps ids, order and time.
- `class RockTracker`:
  - `void on_elevation(const Elevation& e)`: findBumps(kRockBumps) on it; each bump within
    0.2 m of a tracked rock updates its size; within 0.2 m of a forgotten place is ignored;
    otherwise a new rock, next id (0, 1, 2, …; never reused), place = top cell, ground =
    top − (rise found: top minus the ring median).
  - `void on_points(const Points& p)`: refines places and forgets rocks, as above.
  - `Rocks rocks(double time) const`: tracked rocks by id, at most kMaxRocks; `in_bin` 0.
  - Constants `kMatch = 0.2`, `kForgetScans = 3`.

- [ ] **Step 1: Failing tests** in test_robot:
  - truth: three rocks, the middle in_bin → two, ids 0 and 2.
  - findBumps(kRockBumps) on the true map of `sim3d` (`world_height`, every cell) → empty.
  - The true map plus the six sample rocks rasterised (cells within size/2 of a rock raised to
    ground + 0.6 × size) → `RockTracker::on_elevation` gives 6 rocks, each within 0.1 m.
  - The same map again → still 6, same ids. One rock moved by 0.15 m → same id; by 0.5 m → a
    new id 6.
  - Points: a ring of synthetic hits on rock 0's sides 2 cm off-centre one way → after
    `on_points`, its place within 0.03 m of the true centre.
  - Forgetting: 3 scans with ground hits at rock 0's centre and nothing raised → gone; the
    same elevation again → still gone; 2 such scans then one with raised hits → kept.
  - 20 rasterised rocks → `rocks().count == kMaxRocks`.
- [ ] **Step 2: Run** `./build/test_robot` — Expected: compile error (no rock_detection.hpp).
- [ ] **Step 3: Implement.** Ring median as in findBumps (cells 0.2–0.4 m around the top).
- [ ] **Step 4: Run** `./build/test_robot` — Expected: pass.
- [ ] **Step 5: Commit** "feat: track rocks from bumps and lidar points".

### Task 3: Rocks from the simulated lidar

**Files:** Modify `src/world3d.hpp`, `src/sim3d.cpp` (the scan moves into World3d),
`CMakeLists.txt`; create `tests/test_rocks_sim.cpp` (MuJoCo only, `add_test(NAME rocks_sim)`).

**Interfaces — Produces:** `void World3d::scan(Points& out, std::mt19937& random)` (the noisy
lidar turn sim3d publishes); `void World3d::place_rover(double x, double y, double yaw)`
(at rest, on the ground, for tests).

- [ ] **Step 1: Failing test** `test_rocks_sim`: for poses along the route — (0, 0, 0),
  (1.5, 0, 0), (6, 0, π/2), (6, 2.5, π/2), (6, 5, π), (3, 5, π), (0, 5, −π/2), (0, 2.5, −π/2)
  — place the rover, step 0.5 s, scan 5 times 0.1 s apart into an ElevationMap
  (`add_points`) and the tracker (`on_points`), then `on_elevation`. Then: every sample rock
  within 3 m of a pose is found within 0.05 m (x, y) of `rocks()` truth; no other rocks.
  Then put rock 0 into the bin, place the rover 1.5 m from rock 0's old place facing it, scan
  5 times → rock 0's id is gone; the others stay.
- [ ] **Step 2: Run** `./build/test_rocks_sim` — Expected: compile error (no `scan`).
- [ ] **Step 3: Implement** `scan` (moved from sim3d) and `place_rover`. Tune the
  Decisions-section constants only if the test demands it, with a ledger ruling.
- [ ] **Step 4: Run** `ctest --test-dir build` — Expected: all pass.
- [ ] **Step 5: Commit** "test: find the rocks from the simulated lidar".

### Task 4: rock_detector

**Files:** Create `src/rock_detector.cpp`; modify `CMakeLists.txt` (program list, links
`ihrs::algo`), `run3d.sh` (starts `rock_detector --source $MAP`), `tests/drive3d_route.sh`
(`/rocks` alive; after the run, at least the rocks within 3 m of the trail… simplified to:
`/rocks` count ≥ 1 in sensors mode, == 6 in truth mode), `README.md`.

- truth: `Input<Rocks>` `/rocks_true` → `rocks_from_truth` → `/rocks`.
- sensors: `Input<Elevation>` `/elevation`, `Input<Points>` `/points` → RockTracker; publish
  `/rocks` after each `/elevation`. Prints "rock_detector: rock 3 at (4.52, -1.01), 0.10 m" for
  each new rock and "… rock 3 gone" when forgotten.
- Usage error → exit 2. Node on the heap.

- [ ] **Step 1: Extend `drive3d_route.sh`** as above — Expected: FAIL "missing: /rocks".
- [ ] **Step 2: Implement** rock_detector, run3d.sh, README section "Finding rocks".
- [ ] **Step 3: Run** `ctest --test-dir build` and the no-MuJoCo build — Expected: all pass,
  0 warnings.
- [ ] **Step 4: Commit** "feat: rock_detector publishes the rocks it knows of".

Then ASan on test_robot, test_rocks_sim and one route test at SPEED=1; push; PR; CI; ask
before merging.
