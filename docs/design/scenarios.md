# Scenario runner

Status: accepted (2026-12-26), built: worlds from a seed in #21, then the runner.
Step 3 of "Later: the demo robot" in the InHouseROS roadmap,
first part of [automation and RL](https://github.com/Blacklotus89898/InHouseROS/blob/main/docs/design/rl-and-automation.md).

## Why

The 3D rover is judged today by one run on one world, watched on screen or checked by a test.
RL needs, and the classical stack deserves, judging by numbers: many unattended runs on worlds
the stack has never seen, each written down the same way, so that two drivers (or two settings)
can be compared on the same seeds.

## Goals

- `sim3d --seed N` builds a different world for each seed; seed 0 is today's world, unchanged.
- `scenario <file>` runs the whole stack headless once, ends on success, tip-over or timeout,
  and appends one CSV row of results.
- `scripts/sweep.sh` runs one scenario file over many seeds, side by side.
- First kind of scenario: drive the route once around.

## Non-goals

- Rock collecting as a scenario: a second kind, later.
- A `/sim_reset` topic (in the RL design): the mappers, the rock detector and the planner all
  keep state, so each would need a reset. A fresh `ihrs launch` per run costs 1–2 s and resets
  everything.
- Recording a bag of every run, planner or arbiter settings in the file: later, when a question
  needs them.
- The nightly CI sweep: its own PR, once a first sweep shows which success rate to require.

## Approaches

What varies between runs:

- **A. Random terrain from a seed (chosen).** The stack meets ground it has never seen, which is
  also what RL needs.
- B. One terrain, varied settings only: smaller, but it only tunes settings on one world.

How the runner is built:

- **1. A `scenario` program in C++, plus a sweep script (chosen).** It reads the topics
  directly, so it sees every pose (a short tilt is not missed) and measures distance, climb and
  planner wins exactly. RL reuses it unchanged.
- 2. Everything in bash, polling `ihrs topic echo`: nothing to compile, but it samples every
  0.2 s and the metrics get clumsy in awk.

The user picked A and 1.

## Design

### Worlds from a seed (`src/terrain.hpp`)

The fixed functions become a `World` built by `make_world(unsigned seed)`: hills, the ridge
and the terrain rocks. `World::height`, `world_height`, `slope` and `samples` replace the free
functions; only `sim3d`, its model (`rover_model.hpp`) and `world3d.hpp` use them. Every other
program learns the ground from topics (`/elevation_true`, `/rocks_true`, the lidar).

- **Seed 0** is exactly today's world (the same hills, ridge and rocks), so the demo and every
  test stay as they are.
- **Other seeds**, drawn with `std::mt19937(seed)`:
  - 3 to 6 hills, 0.4 to 1.2 m high, 1.0 to 2.0 m wide;
  - the ridge always runs along y at x = 3, so the first leg must go around it. Its height is
    0.8 to 1.4 m, and it ends between y = 1.5 and 4.0, so the far leg at y = 5 passes where
    it has ended;
  - 3 to 6 terrain rocks, 0.2 to 0.3 m in radius.
- **Drivable:** a drawn world is kept only if the ground within 1 m of each route corner is
  gentler than 10 degrees, no hill is centred within 1.5 m of a corner, and no rock is within
  0.6 m of a route leg. Otherwise the generator draws again from the same random stream, so a
  seed always gives the same world.
- The sample rocks (for collecting) keep their places, on the drawn ground.
- `sim3d --seed N` (default 0) builds that world.

### One run: `scenario` (`src/scenario.cpp`)

```
scenario <file> [seed=N] [map=truth|sensors] [--csv results.csv] [--view]
```

The file holds `key = value` lines (`#` comments). The command line overrides them.

```
seed = 7
map = sensors       # truth or sensors, as in run3d.sh
speed = 4           # times real time
time_limit = 240    # simulated seconds
```

- **Start:** sets `ROBOT_NS=s<seed>_<pid>`, so that runs side by side do not meet, and runs
  `ihrs launch launch/rover3d.launch seed=<seed> map=<map>`. `rover3d.launch` gains
  `seed`, passed to `sim3d --seed`. The scenario owns `/sim_speed`, publishes the speed once
  the simulator is up, and starts the clock of the run when `/clock` first ticks.
- **Watch**, from its own subscriptions:
  - `/clock`: the run's simulated time;
  - `/pose3d`: distance driven (sum of steps in x, y), metres climbed (sum of rises), maximum
    roll and pitch;
  - `/goal`: progress (waypoint, laps done);
  - `/decision`: how many decisions each planner won, and how often the winner changed;
  - `/mission_status`, with `mission = <file>` (docs/design/missions.md): steps done and
    skipped, and its end.
- **End:** `reached` when `/goal` reports one lap done (with a mission instead: `done`, or
  `mission_failed` when it gives up); `tipped` at 30 degrees of roll or
  pitch; `timeout` when the run's simulated time passes `time_limit`; `failed` when `ihrs
  launch` exits first (a required program gave up). Then SIGINT to `ihrs launch`, and wait.
- **Row**, appended to `--csv` (default `scenarios.csv`, with a header when the file is new):
  `seed,map,result,time_s,distance_m,climbed_m,max_roll_deg,max_pitch_deg,wins_astar,wins_prm,wins_rrt,wins_rrtstar,switches,restarts,driver,steps_done,steps_skipped,skipped_no_rock`
  (`restarts`: the `restarting` lines of `ihrs launch`). The same row is printed.
- Exit status: 0 for `reached` or `done`, 1 otherwise, 2 for a bad file or option.

### Many runs: `scripts/sweep.sh`

```
scripts/sweep.sh <file> <first seed> <count> [jobs] [results.csv]
```

Runs `scenario` for each seed, `jobs` at a time (default: cores / 4, as each run is a dozen
programs), each into its own CSV, then joins them into one file sorted by seed and prints the
success rate and the median time of the runs that reached.

### Tests

- `tests/test_robot.cpp`: `make_world(0)` equals today's world at sample points; seeds 1 to 50
  are each drivable by the rules above, and the same seed gives the same world twice; two
  seeds differ.
- `tests/scenario.sh` (ctest): one scenario on seed 0, `truth`, at x8: `reached`, one row with
  14 fields, and no segment left behind. Then seed 1 runs to a row (any result), so a drawn
  world loads in MuJoCo.

## Left to the builder

The order of draws in `make_world`, the exact CSV number formats, and how `scenario` reads
`ihrs launch`'s output (a pipe it drains).
