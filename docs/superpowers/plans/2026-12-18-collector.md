# The Collector Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** `collector [--auto]` drives the rover to a rock, picks it up with the arm and drops it
in the bin, on `/collect` or by itself.

**Architecture:** The pickup is a pure function in `src/collector.hpp`: state and inputs in,
next state and commands out, tested step by step without the simulator. The `collector`
program wires it to topics: `/rocks`, `/pose3d`, `/odom`, `/arm_state`, `/goal`, `/collect` in;
`/detour`, `/arm_auto`, `/collector` out. The planner turns `/detour` into `/goal`; the
controller holds the rover still at a goal it has reached. A MuJoCo test runs the pickup on
`World3d` with the rover parked by a rock.

**Tech Stack:** C++20, InHouseROS v0.11.0, MuJoCo 4.2.

**Spec:** `~/dev/projects/InHouseROS/docs/design/rover-arm.md`, "Demo: the collector (PR 4)".

## Global Constraints

- One pickup: approach (detour to a point short of the rock, arrival within 0.15 m), reach
  (open, 10 cm above, tool down, go down), grasp (until pads pass 5 N or 2 s), lift 20 cm and
  check (held: opening > 2 cm and both pads press), place (over the bin, open, stow). At most
  2 retries, re-reading `/rocks`.
- `/collect` f64: -1 nearest rock, else an id; ignored while a pickup runs. `--auto`: after
  each pickup and when `/rocks` changes while driving, the nearest rock within 2 m of the
  current leg (rover → route goal), not collected and not failed twice.
- `/collector` (`CollectorState`); each change printed in plain words. No reach while tilted
  more than 15 degrees.
- One publisher stays on `/goal` (the planner). Big nodes on the heap after `ctx`; the build
  without MuJoCo keeps working; lines ≤ 100 columns.

## Decisions this plan makes (not in the design)

- Stand-off 0.6 m from the rover's centre to the rock, not 0.5: the grasp tested in
  `test_arm_sim` has the rock 0.6 m ahead (0.35 m from the arm's base). The arm's waist turns,
  so the rover's final heading does not matter as long as the rock is in reach.
- Detour goals carry `waypoint = 1000 + detour id`, so the path planners, arbiter and controller
  (which match paths to goals by waypoint) replan for it.
- The controller on the hills stops when a fresh path's goal is within 0.15 m (holds still
  while the arm works). The route planner advances at 0.4 m, so the route never hits this.
- Each arm step waits a fixed simulated time, as in `test_arm_sim`: above 3 s, down 2 s,
  squeeze ≤ 2 s, lift 3 s, over the deck 3 s, over the bin 6 s, open 3 s, stow 3 s. The tip
  goes over the deck (0.45, 0, 0.30) before the bin: swinging low drags the rock into the
  chassis.
- Unreachable target, or an approach over 60 simulated s: the try fails. A retry starts with a
  new approach (from where the rover is: arrival is immediate when it is already there).
- Rock places come from `/rocks` (world) and `/pose3d` (roll, pitch, yaw), into the rover's
  frame. Target height: the rock's z − 0.01 (its centre, from `/rocks`).
- "Failed twice" in `--auto`: 2 pickups of that rock that ran out of retries.

## Review Focus

1. A `/collect` for an id not in `/rocks`, or with no rocks: nothing starts, a line says why
   (Task 2).
2. The rock vanishes from `/rocks` mid-pickup (collected rock forgotten by the detector, or
   in the bin in truth mode): the pickup goes on with the place it had (Task 2).
3. Squeezing on nothing (opening near 0 at lift): a retry, not a "collected" (Task 2).
4. `teleop` takes the arm mid-pickup: the collector's commands are overridden by the mux;
   when the keyboard is quiet the collector's sequence continues on its timing (documented,
   not fixed).
5. The rover is tilted past 15 degrees when the reach would start: it waits, and fails the try
   after 10 s (Task 2).

---

### Task 1: Detours and holding still

**Files:** Modify `src/messages.hpp`, `src/robot.hpp` (or `planning.hpp`), `src/planner.cpp`,
`src/planning.hpp` (`autopilot`), `tests/test_robot.cpp`.

**Interfaces — Produces:**
- `struct Detour { double x{0}, y{0}; std::int32_t id{0}, active{0}; };` (f64x2,i32x2)
- `inline constexpr int kDetourWaypoint = 1000;`
- `Goal detour_goal(const Detour& d, int lap)` → `{d.x, d.y, kDetourWaypoint + d.id, lap}`.
- `inline constexpr double kHoldDistance = 0.15;` `autopilot` on the hills returns {0, 0} when
  a path is given and the rover is within 0.15 m of the goal.
- `planner`: `Input<Detour>` `/detour`. Active → publish `detour_goal` (once per change of id,
  x, y), the route does not advance. Inactive after active → publish the route's goal. Prints
  "planner: detour to (x, y)" and "planner: back on the route".

- [ ] **Step 1: Failing tests:** `detour_goal({1, 2, 3, 1}, 2)` gives (1, 2, 1003, 2);
  `autopilot(&path, goal at 0.1 m, odom, &pose)` → speed 0 and turn 0; at 0.5 m → speed > 0.
- [ ] **Step 2: Run** `./build/test_robot` — compile error.
- [ ] **Step 3: Implement.**
- [ ] **Step 4: Run** `ctest --test-dir build` — all pass.
- [ ] **Step 5: Commit** "feat: the planner takes detours, the rover holds at its goal".

### Task 2: The pickup, as a pure function

**Files:** Create `src/collector.hpp`; modify `src/messages.hpp`, `tests/test_robot.cpp`.

**Interfaces — Produces:**
- `struct CollectorState { double time{0}; std::int32_t state{0}, target{-1}, tries{0},
  collected{0}, failed{0}; };` (f64,i32x5 + pad: f64,i32x6)
- `enum class Step { Idle, Approach, Above, Down, Squeeze, Lift, Deck, OverBin, Release, Stow };`
  `const char* step_name(Step)`.
- `struct CollectorInput { double time; Pose3d pose; Odom odom; ArmState arm; Rocks rocks;
  std::optional<Goal> route_goal; std::optional<double> request; bool automatic; };`
- `struct CollectorOutput { std::optional<ArmCommand> arm; std::optional<Detour> detour;
  std::string say; };` (`say` empty when nothing changed)
- `class Collector { public: CollectorOutput step(const CollectorInput&);
  CollectorState state(double time) const; };`
- Helpers: `std::optional<std::array<double, 3>> to_rover_frame(const Pose3d&, double x,
  double y, double z)`; `int pick_rock(const Rocks&, double x, double y, double request)`
  (-1 nearest, else that id; -1 if none); `int auto_rock(const Rocks&, const Odom&, const Goal&,
  collected, failed)`.

- [ ] **Step 1: Failing tests** (in test_robot), driving `step` with hand-made inputs:
  - `/collect -1` with rocks at 2 m and 3 m → Approach, target = the 2 m one, detour 0.6 m
    short of it, active; `say` names it.
  - Odom within 0.15 m of the detour point → Above; arm command = `arm_reach` of the rock 10 cm
    higher, opening `kMaxOpening`; after 3 s → Down; 2 s → Squeeze (opening 0); pads 6 N →
    Lift at once; 3 s later with opening 0.05 and pads 4 N → Deck → (3 s) OverBin → (6 s)
    Release (opening `kMaxOpening`) → (3 s) Stow → (3 s) Idle; collected 1; detour inactive.
  - Lift with opening 0.005 → Approach again, tries 2; three failures → Idle, failed 1.
  - `/collect 7` with no rock 7, or no rocks → stays Idle, `say` says why.
  - The target leaves `/rocks` during Down → goes on.
  - Pose pitched 20 degrees at arrival → stays Approach; after 10 s → the try fails.
  - Rock out of reach in the rover frame (2 m ahead at arrival) → the try fails.
  - `/collect` while running → ignored.
  - `--auto`: rocks at 1 m and 3 m from the leg (0, 0) → (6, 0) → picks the 1 m one; with it
    collected → none (the other is beyond 2 m).
  - `to_rover_frame` with yaw π/2: world (0, 1) from the rover at the origin → (1, 0).
- [ ] **Step 2: Run** `./build/test_robot` — compile error.
- [ ] **Step 3: Implement.**
- [ ] **Step 4: Run** `./build/test_robot` — pass.
- [ ] **Step 5: Commit** "feat: the pickup sequence, step by step".

### Task 3: A pickup in the simulator

**Files:** Create `tests/test_collect_sim.cpp`; modify `CMakeLists.txt` (MuJoCo only,
`add_test(NAME collect_sim)`).

- [ ] **Step 1: Write the test:** for rocks 0, 2 and 3 (8, 6, 12 cm): place it 0.6 m ahead of
  the rover (`place_rock`), settle 1 s, request it; each 5 ms step feeds `Collector::step` with
  `world.arm_state()`, `world.rocks()`, the rover's pose and odom from `World3d` (add
  `World3d::pose3d()` and `odom()` if missing), applies the arm command, steps the world. Until
  Idle or 60 s: the rock is in the bin, collected 1. Then once more with the rock's place 3 cm
  off (as the lidar gives it): still in the bin.
- [ ] **Step 2: Run** — compile error (or fails before the helpers exist).
- [ ] **Step 3: Implement** the World3d helpers; tune only the Decisions-section timings if
  the test demands it, with a ledger ruling.
- [ ] **Step 4: Run** `ctest --test-dir build` — all pass.
- [ ] **Step 5: Commit** "test: a pickup in the simulator".

### Task 4: collector

**Files:** Create `src/collector.cpp`, `tests/collector.sh` (MuJoCo only); modify
`CMakeLists.txt`, `run3d.sh` (`collector --auto` when `AUTO=1`, else `collector`), `README.md`.

- `collector [--auto]`; anything else → usage, exit 2. Runs `step` at 50 Hz; publishes
  `/arm_auto` while a pickup runs, `/detour` on change, `/collector` at 2 Hz and on change;
  prints each `say`.
- `tests/collector.sh <bin>`: sim3d, rock_detector truth, mux, planner --3d, collector;
  `/collect 0` → `/detour` active at 0.6 m short of rock 0, `/goal` waypoint 1000, `/collector`
  state Approach; `/collect 7` → a line "no rock 7"; all exit cleanly, no segments left.

- [ ] **Step 1: Write** `tests/collector.sh` — FAIL (no collector).
- [ ] **Step 2: Implement** collector.cpp, run3d.sh, README "Collecting rocks".
- [ ] **Step 3: Run** `ctest --test-dir build` and the no-MuJoCo build — all pass, 0 warnings.
- [ ] **Step 4: Commit** "feat: collector picks up rocks on command or by itself".

Then ASan on test_robot, test_collect_sim and collector.sh; push; PR; CI; ask before merging.
A full drive-and-collect run in CI is PR 5's `collect.sh`.
