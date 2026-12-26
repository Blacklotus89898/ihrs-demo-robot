# Scenario Runner Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Worlds from a seed, then a `scenario` program and `sweep.sh` that judge the 3D rover over many of them.

**Architecture:** `terrain.hpp` gains a `World` made by `make_world(seed)`; `sim3d` builds its
model from one. `scenario` starts `ihrs launch` under its own `ROBOT_NS`, watches the topics,
ends the run and appends a CSV row. Two PRs: Tasks 1–2 (worlds), Tasks 3–5 (runner).

**Tech Stack:** C++20, InHouseROS v0.15.0, MuJoCo, bash, the demo's own `CHECK` tests.

**Spec:** `docs/design/scenarios.md`

## Global Constraints

- Seed 0 is exactly today's world; the existing tests pass unchanged.
- Seed draws: `std::mt19937(seed)`; 3–6 hills, 0.4–1.2 m high, 1.0–2.0 m wide; ridge along y
  at x = 3, 0.8–1.4 m high, fading out over 1 m from a start y in [1.5, 3.0]; 3–6 rocks,
  radius 0.2–0.3 m.
- Drivable: slope < 10° within 1 m of each route corner, no hill centre within 1.5 m of a
  corner, no rock within 0.6 m of a route leg; else redraw from the same stream.
- CSV header, verbatim:
  `seed,map,result,time_s,distance_m,climbed_m,max_roll_deg,max_pitch_deg,wins_astar,wins_prm,wins_rrt,wins_rrtstar,switches,restarts`
- Results: `reached` (one lap done), `tipped` (roll or pitch ≥ 30°), `timeout` (simulated time
  past `time_limit`), `failed` (`ihrs launch` exited first). Exit 0 for `reached`, 1 otherwise,
  2 for a bad file or option.
- Demo style: 4-space indent, 100 columns; no `.clang-format` here, so format by hand.
- `ctest -j8` and the CI sanitize job stay green.

## Review Focus

- A seed whose drawn worlds keep failing the drivable rules: the draw loop must end (cap at
  1000 tries, then throw naming the seed).
- `scenario` killed with Ctrl+C mid-run: it must stop `ihrs launch` (SIGINT) and leave no
  segments.
- `ihrs launch` failing to start (missing build): result `failed`, not a hang.
- Two `scenario` runs at once on the same seed: different `ROBOT_NS` (pid in it), no clash.
- `/decision` with `winner = -1` (no path): counted as no win, not an index.

---

### Task 1: Worlds from a seed (`src/terrain.hpp`)

**Files:** Modify `src/terrain.hpp`; Test `tests/test_robot.cpp`.

**Interfaces:**
- Produces: `struct Hill { double x, y, height, width; };`
  `struct World { std::vector<Hill> hills; double ridge_height; double ridge_end; std::vector<Rock> rocks;`
  `double height(double x, double y) const; double height_with_rocks(double x, double y) const;`
  `double slope(double x, double y) const; std::vector<float> samples() const; bool drivable() const; };`
  `World make_world(unsigned seed);` `const World& default_world();` (seed 0, built once).
  `terrain_height`, `world_height`, `terrain_slope`, `terrain_samples`, `terrain_rocks` stay and
  forward to `default_world()`.

- [ ] **Step 1: Failing tests** in `tests/test_robot.cpp`:
  - `world 0 is today's`: a verbatim copy of today's `terrain_height`/`world_height` in the test
    (`old_height`, `old_world_height`); on a 0.25 m grid over the field, both equal
    `make_world(0)` within 1e-12.
  - `seeds 1-50 are drivable and repeatable`: each `make_world(s).drivable()`; heights of
    `make_world(s)` twice equal at 100 points; `make_world(1)` and `make_world(2)` differ
    somewhere; the ridge blocks leg 1: `height(3, 0) - height(1.5, 0) > 0.5`; every height in
    `[0, kTerrainTop)`.
- [ ] **Step 2:** build and run the tests → Expected: compile FAILS (no `make_world`).
- [ ] **Step 3: Implement** `World` from today's constants for seed 0; for other seeds draw in
  the order hills, ridge, rocks, and redraw until `drivable()` (at most 1000 tries, then
  `std::runtime_error("no drivable world for seed N")`).
- [ ] **Step 4:** `ctest --test-dir build -j8` → Expected: all pass.
- [ ] **Step 5: Commit** `feat: worlds drawn from a seed`.

### Task 2: `sim3d --seed`

**Files:** Modify `src/rover_model.hpp` (`rover_mjcf(const World&)`), `src/world3d.hpp`
(`explicit World3d(const World& world = default_world())`, checks against `world.height`),
`src/sim3d.cpp` (options `--seed N` and `--view [picture]` in any order; `/elevation_true`
from `world.height_with_rocks`), `CMakeLists.txt`, `launch/rover3d.launch` (`seed = 0` in
`[set]`, `sim3d --seed ${seed} ${view}`), `run3d.sh` (`SEED=` env → `seed=`), README.
Test: new `tests/test_world_sim.cpp` (MuJoCo, like `test_arm_sim`), registered as a ctest.

- [ ] **Step 1: Failing test** `test_world_sim`: for seeds 0–5, `World3d(make_world(s))` loads,
  and after 2 simulated s with no command the rover's roll and pitch stay under 10°.
- [ ] **Step 2:** build → Expected: FAILS to compile (`World3d(const World&)` missing).
- [ ] **Step 3: Implement**; a bad `--seed` value prints the usage and exits 2.
- [ ] **Step 4:** `ctest --test-dir build -j8` → Expected: all pass, `drive3d` included.
- [ ] **Step 5: Commit** `feat: sim3d --seed N drives on another world`; open **PR 1**.

### Task 3: Scenario files and run statistics (`src/scenario.hpp`)

**Files:** Create `src/scenario.hpp`; Test `tests/test_robot.cpp`.

**Interfaces:**
- Produces: `struct ScenarioSpec { unsigned seed{0}; std::string map{"sensors"}; double speed{4}; double time_limit{240}; };`
  `ScenarioSpec parse_scenario(const std::string& text, const std::vector<std::string>& overrides);`
  (throws `std::invalid_argument` naming the line or key);
  `class RunStats { void pose(const Pose3d&); void goal(const Goal&); void decision(const Decision&); void restarted(); std::optional<std::string> result(double sim_time, double time_limit) const; std::string csv_row(const ScenarioSpec&, const std::string& result, double sim_time) const; };`
  `inline constexpr const char* kCsvHeader = "...";` (verbatim from Global Constraints).

- [ ] **Step 1: Failing tests**: parsing (comments, spaces, overrides win, unknown key,
  bad number, `map` other than truth|sensors); `RunStats`: distance of three poses on a
  3-4-5 triangle = 5, climb counts rises only, max roll/pitch in degrees, `tipped` at 30°,
  `reached` when `Goal::lap >= 1`, `timeout` past the limit, nothing before; wins count
  `winner` 0–3 and ignore -1, `switches` counts winner changes; `csv_row` has 14 fields.
- [ ] **Step 2:** build → Expected: FAILS to compile.
- [ ] **Step 3: Implement** (header only, no messaging).
- [ ] **Step 4:** tests → Expected: pass.
- [ ] **Step 5: Commit** `feat: scenario files and run statistics`.

### Task 4: The `scenario` program

**Files:** Create `src/scenario.cpp`; Modify `CMakeLists.txt` (built with sim3d); Create
`tests/scenario.sh` (ctest `scenario`, needs sim3d).

**Interfaces:**
- Consumes: Task 3's `ScenarioSpec`, `RunStats`, `kCsvHeader`; `launch/rover3d.launch` `seed`.

- [ ] **Step 1: Failing test** `tests/scenario.sh`: `scenario` on a file with `seed = 0`,
  `map = truth`, `speed = 8`, `time_limit = 240` and `--csv "$tmp/r.csv"` exits 0, the CSV has
  the header and one row with 14 fields and `reached`; then `seed=1 map=sensors time_limit=20`
  gives a row (exit 0 or 1); no `/dev/shm/robot_s*` left by either.
- [ ] **Step 2:** run it → Expected: FAILS (no `scenario`).
- [ ] **Step 3: Implement**: set `ROBOT_NS=s<seed>_<pid>` before any topic; `SDL_VIDEODRIVER=dummy`
  unless `--view`; fork `ihrs launch <dir>/launch/rover3d.launch seed= map= rocks=<map>`
  (ihrs from `$IHRS` or `.deps/install/bin/ihrs` next to the launch dir, else `PATH`) with its
  output on a pipe drained by a thread that counts `restarting in` lines; publish `/sim_speed`
  once `/clock` ticks; poll at 20 Hz for `result()` or the child's exit (`waitpid` WNOHANG);
  SIGINT/SIGTERM to `scenario` also end the run; then SIGINT the child, wait, append the row
  (header if the file is new), print it, exit by the rules.
- [ ] **Step 4:** `ctest --test-dir build -j8` → Expected: all pass.
- [ ] **Step 5: Commit** `feat: scenario runs the rover once and writes a row`.

### Task 5: `scripts/sweep.sh` and docs

**Files:** Create `scripts/sweep.sh`, `scenarios/route.scenario` (seed 0, sensors, x4, 240 s);
Modify `README.md` (a "Scenarios" section), `docs/design/scenarios.md` (status accepted).

- [ ] **Step 1:** `sweep.sh <file> <first seed> <count> [jobs] [out.csv]`: `xargs -P` over
  seeds, each `scenario ... seed=S --csv <tmpdir>/S.csv`, then one header plus rows sorted by
  seed into `out.csv` (default `sweep.csv`), and a line `reached N of M (P%), median time T s`.
- [ ] **Step 2: Verify** `scripts/sweep.sh scenarios/route.scenario 1 8 2` → Expected: 8 rows,
  the summary line, no segments left. Record the numbers in the README.
- [ ] **Step 3: Commit** `docs: scenarios and sweep.sh`; open **PR 2** after PR 1 is merged.
