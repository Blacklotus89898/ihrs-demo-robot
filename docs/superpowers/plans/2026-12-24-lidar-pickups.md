# Lidar pickups Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Make pickups with rocks from the lidar reliable enough for CI: the rover lines up
without looping, the detector drops a rock once it is collected, and `collect_sensors` runs in
CI with both pickups.

**Architecture:** Two changes to the pure classes (`Collector` in `src/collector.hpp`,
`RockTracker` in `src/rock_detection.hpp`), each unit-tested in `tests/test_robot.cpp`, and
one new input in `rock_detector` (`/collector`, sensors mode).

**Tech Stack:** C++20, MuJoCo 4.2, bash with the `ihrs` CLI.

**Spec:** InHouseROS `docs/design/rover-arm.md`. Findings from 2026-12-24:
- **Lining up loops:** 2 of 8 sensors runs spent their first try "turning to face" 3 times,
  then failed. The turn goal is 0.2 m away (`kTurnStep`), but the controller holds within
  0.15 m (`kHoldDistance`), so the rover moves about 5 cm and hardly turns. The retry backs
  off to 1.1 m (the lead-in) and comes in straight, and it worked every time.
- **Stale rock:** right after a pickup, `/rocks` still lists the rock taken. The tracker forgets
  a rock only when rays pass through its place, and `kOwnLoadRange` (1 m) ignores everything
  that close to the lidar.
- **Rock beside the bin:** 1 in 18 first pickups dropped the rock beside the bin; it did not
  happen again in 8 runs. Out of scope (no sensor sees the bin; see Ruling in Task 3).

## Global Constraints

- Branch `feat/lidar-pickups`; lines ≤ 100 columns; no new warnings; the build without MuJoCo
  builds and its 4 tests pass.
- Demo tests use `CHECK`; bash tests use the `ihrs` CLI.
- Ask before merging.

## Review Focus

1. A `/collector` whose `collected` count rises while its target is not in `/rocks` (truth
   mode, or already forgotten): the detector changes nothing (Task 2 test).
2. A `collector` restarted: its `collected` count starts at 0 again; the detector must not
   forget anything because the count went down (Task 2 test).
3. A rock forgotten as collected must not be found again at its old place from the height
   map's leftover mark (Task 2 test: the place goes into `gone_`).
4. The lead-in to face the rock repeated without limit: it counts as a turn (`kMaxTurns`)
   (Task 1 test).
5. `collect_sensors` flakiness in CI: 10 local runs with both pickups before registering it
   (Task 3).

---

### Task 1: Face the rock by backing off, not by a short turn

**Files:** Modify `src/collector.hpp`; Test `tests/test_robot.cpp` (the "backwards" block).

- [ ] **Step 1:** Change the "backwards" test (rover at the stand-off, facing away). Expect:
  - a detour to the lead-in point (`place + kLeadIn * side`, x = 1.9 for the rock at x = 3);
  - the line "backing off from rock 4";
  - then a detour to the stand-off (x = 2.5) once there, then Above once stopped at 2.5
    facing the rock.
  - Add: the fourth backing off in one try fails with "could not line up with it".
- [ ] **Step 2:** Run `./build/test_robot` and see it fail.
- [ ] **Step 3:** In Approach, "not facing" takes the same path as "too close": a lead-in
  (counted in `turns_`, with a fresh 60 s). "Facing but too far" keeps the 0.2 m step ("moving
  closer"): it drives forward, so it works. Drop `turning_` handling only if nothing still
  uses it.
- [ ] **Step 4:** `./build/test_robot` passes; the full `ctest` passes.
- [ ] **Step 5:** Commit `fix: the collector backs off to face a rock instead of turning short`.

### Task 2: The detector forgets a rock once it is collected

**Files:** Modify `src/rock_detection.hpp` (`RockTracker`), `src/rock_detector.cpp`;
Test `tests/test_robot.cpp` ("rock tracking" block).

**Interfaces:**
- Produces: `void RockTracker::forget(int id)`. It removes that confirmed track and adds its
  place to `gone_`; an unknown id does nothing.
- Produces: `rock_detector --source sensors` reads `/collector` (Latest) and calls
  `forget(target)` when `collected` rises above the last value seen. A first message, or a
  count going down (a restarted collector), only updates the last value.

- [ ] **Step 1:** Failing tests:
  - Confirm a rock (as the existing tracking test does), then `forget(its id)`: `rocks()` no
    longer lists it, and the same points seen again at that place do not confirm it again.
  - `forget(99)` changes nothing.
- [ ] **Step 2:** Run and see them fail (`forget` does not exist).
- [ ] **Step 3:** Implement `forget`. Put the count logic in a small pure helper,
  `std::optional<int> collected_now(const CollectorState& s, int& last)`, which returns the
  target to forget. Test it with: a first message, a rise, no change, a fall (restart).
- [ ] **Step 4:** Wire `/collector` into the sensors detector; print "forgetting rock N:
  collected".
- [ ] **Step 5:** `BOTH=1 tests/collect.sh build sensors`: the second pickup no longer picks
  the first rock. `./build/test_robot` and the full `ctest` pass.
- [ ] **Step 6:** Commit `feat: rock_detector forgets the rocks the collector takes`.

### Task 3: Both pickups with the lidar in CI

**Files:** Modify `tests/collect.sh`, `CMakeLists.txt`, `README.md`.

- [ ] **Step 1:** Run `BOTH=1 tests/collect.sh build sensors` 10 times and record the count.
  - **Gate:** 10/10 → `collect.sh` runs the second pickup in both modes (drop `BOTH`), and
    `collect_sensors` is registered next to `collect_truth`.
  - Below 10/10 → **Ruling:** read each failure. Fix it in this PR only if it is a collector
    bug of the same kind as Tasks 1–2; otherwise leave sensors out of CI and record why.
- [ ] **Step 2:** **Ruling** to record: a rock dropped beside the bin is not detected. Nothing
  sees the bin (the lidar ignores the first metre), so the collector still counts it.
- [ ] **Step 3:** README: the lining-up change, the detector forgetting collected rocks, which
  tests run in CI. Remove the "still lists the rock taken" note.
- [ ] **Step 4:** Full `ctest`; ASan on `test_robot` and `collect.sh sensors` at `SPEED=1`.
- [ ] **Step 5:** Commit `test: both pickups with the rocks from the lidar in CI`. Then the
  InHouseROS roadmap (separate PR, merge after CI): drop the two open lidar notes that are fixed.
