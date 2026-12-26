# Mission minors Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:executing-plans. Steps use checkbox (`- [ ]`) syntax.

**Goal:** Close the deferred minors of the missions plan that change results: targets inside a rock's margin, a collector that stops mid-pick, why a pick was skipped, and CSV files with old headers.

**Architecture:** Small changes to `src/mission.hpp` (+ its node), `src/messages.hpp`, `src/scenario.hpp/.cpp`. One PR.

**Spec:** docs/design/missions.md (Goals, Recovery) and the deferred minors in demo PRs #29, #30.

## Global Constraints

- Demo style: 100 columns, `snake_case`, `member_`, `kConstant`; logic testable without processes.
- Simulated time only. Without a mission everything behaves as today.

## Review Focus

- A drive_to target in a rock's margin with no free cell within 1 m: unchanged (fails on its limit), not a crash.
- The terrain map not known yet: targets are used as written.
- A collector that comes back after being silent: the next pick works.

---

### Task 1: A drive_to into a rock's margin stops beside it

**Files:** `src/mission.hpp`, `src/mission.cpp`, `tests/test_mission.cpp`.
**Interfaces:** `MissionInput` gains `std::function<Vector2(Vector2)> reachable;` (empty until /terrain: the target as is). mission.cpp fills it with `reachable_goal(*terrain_, p)`. A drive_to or return is done within `kReached` of `reachable(target)`, its goal stays the target as written (the planners aim at the same spot themselves), as the route does.
- [ ] Test `drive_into_margin`: reachable maps (6, 0) to (5.4, 0); the rover at (5.35, 0) → next step; without `reachable` the same rover position does not finish the step. RED, implement, GREEN. Commit `fix: a mission's drive into a rock's margin stops beside it`.

### Task 2: Skips that say why, and a collector that stops

**Files:** `src/messages.hpp`, `src/mission.hpp`, `src/scenario.hpp`, `tests/test_mission.cpp`, `tests/test_robot.cpp`, `tests/scenario.sh`, README, docs/design/scenarios.md.
**Interfaces:** `MissionStatus.pad` becomes `no_rock` (skips because no rock was known); `MissionReason::NoCollector` (new, skips). In a pick, `/collector` not heard for 5 s (MissionInput gains `double collector_time`, the time of the last /collector) → the detour is no longer followed, the rover holds, and the step is skipped. CSV gains `skipped_no_rock` after `steps_skipped` (18 fields).
- [ ] Tests: `pick_collector_gone` (collector heard, then silent 5 s while a detour is active: goal becomes a hold, step skipped, reason NoCollector); `no_rock` counted; row ends `,5,1,1`. RED, implement, GREEN. Commit `fix: a mission says why it skipped a pick, and skips one whose collector stopped`.

### Task 3: An old CSV is not mixed with new rows

**Files:** `src/scenario.hpp` (`inline bool header_matches(const std::string& first_line)`), `src/scenario.cpp` (`append_row` throws "csv has other columns: use a new file" when the file's first line is not `kCsvHeader`), `tests/test_robot.cpp`, `tests/scenario.sh` (a file with a 15-column header → exit 1, file unchanged).
- [ ] RED, implement, GREEN; whole ctest. Commit `fix: scenario refuses to append to a CSV with other columns`. Push, PR.

Not in this plan: a crash restart of `mission` starting over (needs saved progress; rare), the on-screen check (yours).
