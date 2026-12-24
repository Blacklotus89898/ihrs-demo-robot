# Collect view and CI pickup (demo PR 5) Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Show the rocks and the collector in `viewer3d`, choose the rock source in `run3d.sh`,
and prove a whole pickup through the real programs in CI, in both rock modes.

**Architecture:** A pure `collector_line(CollectorState)` in `src/collector.hpp` gives the
panel's text (unit-tested). `viewer3d` reads `/rocks_true`, `/rocks` and `/collector` and draws
them. `tests/collect.sh` starts the whole 3D stack and watches `/rocks_true`.

**Tech Stack:** C++20, SDL2, MuJoCo 4.2, bash with the `ihrs` CLI.

**Spec:** InHouseROS `docs/design/rover-arm.md`, section "Demo: viewer, launch and CI (PR 5)".

## Global Constraints

- Branch `feat/collect-view`; lines ≤ 100 columns; `-Wall -Wextra -Wpedantic -Wshadow -Wconversion` clean.
- The build without MuJoCo still builds `viewer3d`, and its 4 tests pass.
- Demo tests use the `CHECK` macro; bash tests use the `ihrs` CLI; each program exits cleanly
  and leaves no `/dev/shm/robot_*` segment.
- Ask before merging.

## Review Focus

1. No `/collector` or `/rocks` publisher (viewer started alone): the panel says
   `NO /COLLECTOR`, no rocks are drawn, nothing crashes (Task 1: `collector_line` of a
   never-received state; viewer runs offscreen in `drive3d_route`).
2. A rock goes into the bin: on the left it becomes a hollow ring where it was picked up, not
   a disc riding on the rover (Task 1).
3. The target id is not in `/rocks` (forgotten by the lidar): no ring, the line still names it
   (Task 1).
4. Sensors mode grips fail more often: `collect.sh sensors` must not be flaky (Task 2: five
   local runs each mode before registering).
5. CI time: both new tests together stay under 4 minutes of wall time (Task 2: run at
   `SPEED=4` like `drive3d_route`).

---

### Task 1: The viewer shows rocks and the collector

**Files:**
- Modify: `src/collector.hpp` (add `collector_line`), `src/viewer3d.cpp`
- Test: `tests/test_robot.cpp`

**Interfaces:**
- Produces: `std::string collector_line(const std::optional<CollectorState>& s)`.

- [ ] **Step 1: Failing tests in `test_robot` ("collector line ok")**

```cpp
CHECK(collector_line(std::nullopt) == "NO /COLLECTOR");
CollectorState idle{};   // state 0, target -1
idle.collected = 2;
CHECK(collector_line(idle) == "COLLECTOR: IDLE  IN BIN 2  GAVE UP 0");
CollectorState busy{3.0, static_cast<int>(Step::Lift), 4, 2, 1, 1, 0};
CHECK(collector_line(busy) == "COLLECTOR: LIFT ROCK 4  TRY 2  IN BIN 1  GAVE UP 1");
```

- [ ] **Step 2: Run, see it fail** — `cmake --build build -j && ./build/test_robot`: does not compile.
- [ ] **Step 3: Implement `collector_line`**: upper-cased `step_name`, with
  `ROCK n  TRY t` only while not idle.
- [ ] **Step 4: viewer3d**:
  - Inputs, all `Start::Latest`: `/rocks_true`, `/rocks`, `/collector`.
  - Left pane: each rock not in the bin is a light grey disc of radius `max(size / 2, 0.12)` m.
    A rock in the bin becomes a hollow ring at its last place on the ground (kept by id).
  - Right pane: each `/rocks` rock is a disc in sand colour.
  - Target: an orange ring of 0.25 m around it, in both panes, while the collector is busy.
  - Panel: `kPanel` grows by 26 px, and `collector_line` goes on a new row below the legend.
    The line is orange while busy and grey when idle.
  - Header comment and usage: add the new topics.
  - Helper: `ring(left, x, y, radius)`, a circle drawn from line segments.
- [ ] **Step 5: Verify**:
  - `./build/test_robot` prints "collector line ok"; the full `ctest` passes; the build without MuJoCo has 0 warnings.
  - `MAP=truth AUTO=1 VIEW=1 ./run3d.sh` with `viewer3d picture.bmp` shows the discs, rings and line.
  - Convert that picture to `docs/viewer3d.png`. No image tools are installed, so use a short
    Python script with only zlib: read the BMP, write the PNG.
- [ ] **Step 6: Commit** `feat: viewer3d shows the rocks and the collector`.

### Task 2: run3d.sh rock source and a CI pickup

**Files:**
- Modify: `run3d.sh`, `CMakeLists.txt`, `README.md`
- Create: `tests/collect.sh`

**Interfaces:**
- Consumes: `/rocks_true` (`f64,i32,i32x97`; per rock: id, in_bin, x, y, z, size), `/pose3d`
  (`f64x7`), the `/collect` segment `/robot_collect`.

- [ ] **Step 1: `tests/collect.sh <bin> truth|sensors`**, failing first:
  - Start the full 3D stack, with `rock_detector` and `terrain_map` on the given source, at
    `SPEED="${SPEED:-4}"`, and `collector --auto`.
  - Phase 1: within 90 simulated seconds (read from `/clock`), `/rocks_true` shows rock 0
    (beside the first leg) with `in_bin 1`.
  - Throughout, `/pose3d` is sampled each second and roll and pitch stay below 30°.
  - Phase 2: stop the collector (SIGINT) and start `collector` without `--auto`. Send
    `/collect -1`. Within 90 more simulated seconds, a second rock has `in_bin 1`.
  - At the end, SIGINT everything: each program exits 0 and no `robot_` segment is left.
  - Print the collector's log on failure, and keep logs in `LOGS=<folder>` as `drive3d_route` does.
  - Run it once before the run3d.sh change exists, to see a failure. It fails only if the
    script itself is wrong, so check that it fails when rock 0 is renamed to rock 9.
- [ ] **Step 2: `run3d.sh`**: `ROCKS=truth|sensors`, defaulting to `$MAP`, passed to
  `rock_detector`. Update the header comment and the README usage lines.
- [ ] **Step 3: Flakiness gate**: run `tests/collect.sh build truth` and `... sensors` five
  times each, and record the pass counts in the ledger. If sensors phase 2 fails at all,
  ruling: in sensors mode phase 2 is skipped and phase 1 must pass 5/5. Grip tuning is out of
  scope.
- [ ] **Step 4: Register** `collect_truth` and `collect_sensors` in `CMakeLists.txt` with MuJoCo
  (like `drive3d_route_${map}`). Then run the full `ctest`, and ASan for `test_robot` and
  `collect.sh truth` at `SPEED=1`.
- [ ] **Step 5: README**:
  - "Collecting rocks": what `viewer3d` now shows, and what `collect.sh` checks.
  - The `ctest` paragraph: mention the pickup test.
  - The screenshot from Task 1.
- [ ] **Step 6: Commit** `test: a whole pickup through the programs, in both rock modes`.
- [ ] **Step 7: Roadmap** (InHouseROS, separate docs PR, merged after CI): tick "An arm on
  the rover, then pick-and-place".
