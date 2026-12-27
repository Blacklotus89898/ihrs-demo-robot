# ihrs demo robot

A simulated two-wheeled robot that crosses a room from corner to corner, maps it with its
lidar, and plans its way around the obstacles with four planners at once: A*, PRM, RRT and
RRT*. An arbiter scores their paths and picks the one to follow. Its parts are separate
programs that talk through shared memory with
[InHouseROS](https://github.com/Blacklotus89898/InHouseROS).

It also has a four-wheeled rover on hills, simulated by MuJoCo, with a five-joint arm: it
maps the terrain with a 3D lidar, finds loose rocks, and collects them into a bin on its deck,
when asked or by itself. See [A rover on hills](#a-rover-on-hills-3d).

## Quick start

On Ubuntu 22.04 or later (other Linux: the same tools by their names there):

```bash
sudo apt install build-essential cmake git curl libsdl2-dev tmux
git clone https://github.com/Blacklotus89898/ihrs-demo-robot.git && cd ihrs-demo-robot
scripts/get_inhouseros.sh   # builds InHouseROS v0.15.0 into .deps/ (a few minutes)
scripts/get_mujoco.sh       # optional: MuJoCo 4.2.0 for the 3D rover
cmake -B build && cmake --build build -j
ctest --test-dir build -j8  # optional: about 30 s
```

Then one of:

```bash
./run.sh                               # the 2D robot crossing the room, with its viewer
./watch.sh                             # the same in tmux, with teleop and live topics
MAP=truth AUTO=1 VIEW=1 ./run3d.sh     # the 3D rover: drives its route, collects the rocks
```

Ctrl+C stops everything. The scripts start the programs listed in `launch/` with
`ihrs launch`, which restarts a program that crashes or hangs. [Run it](#run-it) has the
details and the command-line tools.

![The viewer: the map, the lidar hits (red), the robot, its trail, every planner's path (the chosen one bold) and, on the right, the decision with each planner's score](docs/viewer.png)

| Program | Reads | Publishes | Rate |
| :--- | :--- | :--- | --: |
| `sim` | `/cmd_vel`, `/sim_speed` | `/odom`, `/imu`; `/scan` (360 beams, 4 m); `/clock` | 200 Hz; 10 Hz (simulated time) |
| `mapper` | `/scan` | `/map` (occupancy grid, 5 cm cells, from `ihrs::algo`) | 2 Hz |
| `path_planner astar` (also `prm`, `rrt`, `rrtstar`) | `/odom`, `/goal`, `/map` | `/path_astar` (`/path_prm`, …) | every 1 s and at each new goal |
| `arbiter` | the four `/path_*`, `/goal` | `/path` (the chosen one), `/decision` (all scores) | 5 Hz |
| `controller` | `/odom`, `/goal`, `/path` | `/cmd_vel_auto` | 50 Hz |
| `mux` | `/cmd_vel_auto`, `/teleop` | `/cmd_vel` | 50 Hz |
| `teleop` | the keyboard, `/clock` | `/teleop`; `/sim_speed` | 20 Hz while driving; at a key |
| `planner` | `/odom` | `/goal` | at each waypoint |
| `viewer` (needs SDL2) | `/odom`, `/goal`, `/map`, `/scan`, `/path_*`, `/decision` | | 60 Hz |

Start them in any order. Kill any of them, start it again, and the robot carries on; without
the controller it stops after 0.3 s, and without the arbiter it drives straight at the goal.

## How the robot decides

Each planner plans from the robot to the goal on the map, with obstacles grown by the
robot's radius plus 12 cm. Each path gets a cost, in metres:

```
cost = length + 0.15 x turning (rad) + 6 x max(0, 0.25 - clearance) + 2 x planning time (s)
```

Clearance is the distance from the robot's edge to the nearest wall along the path. The
lowest cost wins; the arbiter switches only when another path is cheaper by 10% and by
0.15 m, so the robot does not hesitate between nearly equal paths. It prints each choice
with every planner's score:

```
waypoint 1: following RRT* (cost 3.78)
  A*    cost  5.66 = 3.24 m, 0.08 m clear,  9.1 rad of turns,   0.2 ms
  PRM   cost  4.21 = 3.03 m, 0.08 m clear,  1.1 rad of turns,   1.5 ms
  RRT   cost  7.05 = 4.06 m, 0.08 m clear, 13.1 rad of turns,   0.0 ms
  RRT*  cost  3.78 = 2.70 m, 0.10 m clear,  1.0 rad of turns,   1.9 ms  <- chosen
```

What to expect: A* (8-connected grid) finds a short path but zigzags; RRT is fastest and
wanders; PRM and RRT* are the smoothest and usually win. Near a goal, all four agree.

`mux` follows the keyboard while `teleop` keeps sending, and the controller otherwise. In
`build/teleop`, press `t` to take control, `w`/`s`/`a`/`d` or the arrow keys to drive, space
to stop, and `t` again to give control back. `p` pauses the simulator, `+` and `-` double or
halve its speed (¼ to 16 times real time). `sim` keeps up with 16 times; `sim3d` runs as
fast as the CPU allows, about 11 times on an 8-core desktop.

## Simulated time

The simulator publishes its time on `/clock`, and runs as fast as `/sim_speed` says. Every
timeout is measured in simulated time: replanning every second, the paths' freshness, the
mux's silence. So the robot drives the same at 4 times real time, and nothing times out
while it is paused. From a terminal, when `teleop` has not set the speed yet:

```bash
ihrs topic pub /sim_speed 4 --as f64 --segment /robot_sim_speed --count 1   # 4 times as fast
ihrs topic pub /sim_speed 0 --as f64 --segment /robot_sim_speed --count 1   # pause
ihrs topic echo /clock --as f64x2                                           # time, speed
```

The viewer shows the time and the speed at the top right, `PAUSED` in red.

## Record and replay

```bash
ihrs bag record runs/lap.bag --for 30    # while the robot runs: every topic
ihrs bag info runs/lap.bag
# stop the robot (Ctrl+C), then:
./replay.sh runs/lap.bag --rate 2        # the viewer shows the run again, twice as fast
```

`replay.sh` passes its options to `ihrs bag play`: `--loop`, or `--topic /odom` to play only
some topics. Played back, `/odom`, `/scan`, `/map`, the paths and the decisions reach the
viewer as if the robot ran; nothing is computed again.

## A rover on hills (3D)

![The rover in MuJoCo, the ridge ahead](docs/sim3d.png)

`sim3d` replaces `sim` with a four-wheeled rover on 16 m x 16 m of hills, simulated by
[MuJoCo](https://mujoco.org). It is optional: `scripts/get_mujoco.sh` downloads MuJoCo 4.2.0
(checked against a pinned hash) into `.deps/`, and CMake builds `sim3d` when it finds it.

```bash
scripts/get_mujoco.sh && cmake -B build && cmake --build build -j
./build/sim3d --view                 # a 3D window that follows the rover; drag to turn, wheel to zoom
./build/mux & ./build/teleop         # drive it from the terminal, as in 2D
```

`./run3d.sh` starts all of the 3D programs, as `launch/rover3d.launch` lists them:

| Program | Does |
| :--- | :--- |
| `sim3d` | the rover, its arm, the rocks and the hills; lidar, IMU, pose |
| `elevation_mapper` | a height map from the lidar (`/elevation`) |
| `terrain_map --source truth\|sensors` | slopes and steps of the real or the seen heights (`/terrain`) |
| `path_planner <algo> --3d`, `arbiter`, `controller --3d`, `planner --3d` | plan, choose and follow paths around the ridge |
| `rock_detector --source truth\|sensors` | the loose rocks (`/rocks`) |
| `collector [--auto]` | picks rocks up into the bin, or carries one to a spot (`/collect`, `/carry`, `/collector`) |
| `mux` | passes on the keyboard's or the automatic commands, for wheels and arm |
| `viewer3d` (needs SDL2) | the real and the seen terrain, the paths and the decision |

It takes `/cmd_vel` and `/sim_speed` and publishes `/odom`, `/imu` and `/clock` like `sim`, so
teleop, the mux, pause and speed, and `ihrs bag` work with it. Only a 3D rover has:

| Topic | What | Rate |
| :--- | :--- | :--- |
| `/pose3d` | x, y, z, roll, pitch, yaw | 200 Hz |
| `/imu3d` | acceleration and turn rate on 3 axes | 200 Hz |
| `/points` | a 3D lidar: 16 rings from -15 to +15 degrees x 360 beams, 15 m, world frame, NaN for a miss | 10 Hz |
| `/elevation_true` | the true height map, 160 x 160 cells of 0.1 m, rocks included | 1 Hz |

The ridge at x = 3 is too steep to climb: drive straight at it and the rover flips over.

### Driving itself around the ridge

```bash
./run3d.sh                 # plans on what its lidar has seen (MAP=sensors, the default)
MAP=truth VIEW=1 ./run3d.sh   # plans on the real heights, with the 3D window
AUTO=1 ./run3d.sh          # also collects the rocks near the route (see Collecting rocks)
ROCKS=truth ./run3d.sh     # knows the rocks from the simulator, not its lidar (default: as MAP)
SEED=7 ./run3d.sh          # another world: hills, ridge and rocks drawn from seed 7
```

The route runs (0, 0) → (6, 0) → (6, 5) → (0, 5). The ridge cuts the first leg, so the
rover has to find its north end, where the ridge fades out.

- `elevation_mapper` fuses each turn of `/points` into one height per 10 cm cell (InHouseROS's
  `ElevationMap`: a measurement counts more the closer it was taken) and publishes
  `/elevation` twice per simulated second.
- `terrain_map --source sensors|truth` takes those heights, or the real ones, and works out
  each cell's slope and step (`traversability()`). It publishes `/terrain`: a cost from 0
  (flat) to 100, blocked past 25 degrees or a 0.15 m step, or unknown. Unknown counts as free,
  so in `sensors` mode the first plans run straight at the ridge and bend around it as the
  lidar sees it.
- The four planners (`path_planner <algo> --3d`) plan on `/terrain`. Blocked cells are grown
  by the rover's size (0.4 m, plus 0.15 m to spare). Each path is also measured for the
  metres climbed and the steepest slope crossed.
- The arbiter's cost adds 3 m per metre climbed and a penalty for slopes past 15 degrees, so a
  short path over a hill can lose to a longer flat one. Its report shows both figures:

  ```
  waypoint 1: following RRT* (cost 10.79)
    A*    cost 12.38 = 10.46 m, 0.18 m clear, 10.1 rad of turns,   0.7 ms, 0.00 m up, steepest 4 deg
    PRM   cost 10.92 = 10.28 m, 0.21 m clear,  2.4 rad of turns,   7.6 ms, 0.01 m up, steepest 4 deg
    RRT   cost 20.05 = 16.99 m, 0.22 m clear, 14.1 rad of turns,   0.2 ms, 0.26 m up, steepest 13 deg
    RRT*  cost 10.79 = 10.10 m, 0.20 m clear,  2.4 rad of turns,   8.5 ms, 0.01 m up, steepest 4 deg  <- chosen
  ```
- `controller --3d` looks further ahead and slows down from 10 degrees of tilt (to 30% at 25).
  It stops at 30 degrees, before the rover can tip over. Without a fresh path it waits,
  instead of driving straight at the goal as the 2D robot does.

![viewer3d: the real terrain, what the lidar saw, and the decision](docs/viewer3d.png)

`viewer3d` (started by `run3d.sh` when SDL2 is found) shows the hills from above twice: the
real terrain on the left, what the lidar has seen on the right, with the one the planners use
marked. Each pane is shaded by height, with cells too steep to drive hatched red and unseen
cells grey, and shows every path (the chosen one bold), the rover at its planning size and its
trail. Below are the arbiter's scores, with the metres each path climbs (CLIMB) and its
steepest slope (STP), plus the rover's roll and pitch. `run3d.sh` always runs the lidar mapper,
so the right pane fills in on `MAP=truth` too. `viewer3d --map truth|sensors [picture.bmp]`
runs it alone.

### The arm

The rover carries a 5-joint arm on the front of its deck (waist, shoulder, elbow, wrist pitch,
wrist roll; links of 0.35, 0.30 and 0.18 m), a two-finger gripper that opens to 15 cm, and a
bin on the rear. Six loose rocks of 6 to 12 cm lie beside the route. The lidar sees the rocks,
but `/elevation_true` does not include them. Each joint turns at most 0.8 rad/s; faster swings
throw a held rock out of the fingers.

| Topic | What | Rate |
| :--- | :--- | :--- |
| `/arm_cmd` | 5 joint targets (rad), the opening between the fingers (m) | from the mux |
| `/arm_state` | joints, opening, each finger pad's force (N), the tool tip in the rover's frame | 50 Hz |
| `/rocks_true` | each loose rock: id, centre, size, whether it is in the bin | 2 Hz |

From the keyboard: in `teleop`, `m` switches to the arm (the rover holds still), `t` takes
control, `w`/`s` move a joint, `a`/`d` pick which, `[` and `]` close and open the gripper, and
`h` folds the arm back. The mux passes `/arm_teleop` on to `/arm_cmd`, or `/arm_auto` when the
keyboard is quiet. Without the mux, set the joints from the terminal:

```bash
ihrs topic pub /arm_cmd 0 0 0 0 0 0.15 --as f64x6 --segment /robot_arm_cmd --rate 20  # straight out
ihrs topic echo /arm_state --as f64x12   # time, 5 joints, opening, 2 pad forces, tip x y z
```

### Finding rocks

`rock_detector --source truth|sensors` publishes `/rocks` twice a second: the loose rocks the
rover knows of, each with an id that stays the same, its centre and its size. From the truth
they are `/rocks_true` minus those in the bin. From the sensors, the rover has to find them:

- The height map is too coarse: each 10 cm cell averages a small rock into the ground around it.
  It gives the ground level, and lidar points 3 cm above that level, or a bump in the map
  (InHouseROS's `findBumps`), mark a place to look at.
- A plane fitted to the raw points on the ground around that place, 16 to 40 cm out, decides:
  points standing 2 cm above it, less than 16 cm apart, are a rock, placed at their mean
  (within 5 cm of its true centre). Steep ground and the edges of boulders are not judged.
- Lidar rays passing through a rock's place, in 3 turns with no sighting between, forget it:
  it was picked up. As the lidar ignores its first metre, a rock taken from beside the rover
  cannot be seen gone that way: the detector also reads `/collector` and forgets the rock the
  collector was after as soon as its count rises.
- `elevation_mapper` leaves out points within 1 m of the lidar: rocks carried in the gripper or
  the bin would otherwise leave marks along the track.

Each rock found is printed (`[rock_detector] 04:12:03.452 info  rock 3 at (7.08, 3.51), 0.06 m`), and each forgotten.

### Collecting rocks

`collector` puts rocks in the bin on the deck. Ask for one with
`ihrs topic pub /collect 3 --as f64 --segment /robot_collect --count 1` (an id from `/rocks`,
or `-1` for the nearest); with `--auto` it picks by itself the nearest rock within 2 m of the
route ahead, then goes back to the route. For each rock it:

1. Chooses where to stand: 0.5 m from the rock, on the rover's side, or the nearest side
   that the planners' map leaves free and that is at least 1.2 m inside the map's edge. From
   closer than 1 m, and not facing it, the rover first backs off to 1.1 m to come in straight.
2. Sends that place on `/detour`. `planner` makes it the goal (waypoint 1000 and up) and the
   route waits; `controller` holds still within 0.15 m of a goal.
3. Once the rover has stopped with the rock 0.42 to 0.6 m away and within 30 degrees of
   straight ahead, works the arm through `/arm_auto` (the mux passes it on): over the rock
   (2 cm past its place, away from the rover: fingers closing behind a rock's centre push it
   away, and the lidar, seeing its near face, places it up to 3 cm short), down, grip, lift, over the deck, over the bin, open, fold. If the rover passes within reach
   it holds there; if it stops too far, a short detour towards the rock brings it closer, and
   if it stops facing away or too close, it backs off to 1.1 m and comes in straight again.
4. Checks the grip after the lift (fingers apart and both pads pressing). A failed try, or a
   place not reached within 60 s, or 10 s tilted over 15 degrees, starts again from a fresh
   approach, up to 3 tries.

The keyboard wins: `teleop` in arm mode overrides `/arm_auto` while it keeps sending, and the
collector's steps go on with their timing meanwhile, so a pickup the keyboard got in the way of
usually ends in a retry. If `collector` stops mid-pickup, `planner` drops its detour after 2
simulated seconds without one and goes back to the route.

**Carrying a rock to a spot.** `ihrs topic pub /carry 3 2 0 --as f64x3 --segment
/robot_carry --count 1` (rock, then x y; rock `-1` for the nearest) picks the rock the same
way, then holds it over the bin and drives to stand 0.5 m short of (2, 0), lined up as on a
rock. It swings the rock over the deck, lowers it to 2 cm above the height it lay at, opens and
folds the arm. A slip on the way (the grip lost for 0.5 s) or a spot it cannot get to gives the
carry up without a retry: the rock is most likely in the bin. Getting there may take 60 s plus
10 s per metre. A spot the planners' map blocks,
or less than 1.2 m inside the map's edge, is refused before the pickup. A rock set down is not
picked again by `/collect -1` or `--auto`.

`/collector` says what it is doing (step, target, try, collected, given up, placed), and each step is
logged (`[collector] 05:34:29.530 info  lifting rock 3 (try 2)`). A `/collect` sent before the collector has heard
the rover, its arm and the rocks waits for them; `/collect -1` skips the rocks it has already
collected. With rocks from the truth it collects all six in about 4 minutes. From the lidar, in
10 runs of `tests/collect.sh`, the first pickup worked 9 times and both 8 times: the rest were
grips that missed 3 times, a rock dropped beside the bin, or rocks the lidar lost track of.

`viewer3d` shows the real rocks on the left (a ring where one was picked up), those found on
the right with the collector's target ringed in orange, and what the collector is doing under
the decision:

![viewer3d during a pickup: rock 0 in the bin, rock 1 lifted onto the deck and ringed on the right](docs/viewer3d-collect.png)

### Missions: a job without the keyboard

A mission is a text file of steps, one per line (`#` starts a comment):

```
drive_to 6 0      # to (6, 0), within 0.25 m
pick nearest      # the collector puts the nearest rock in the bin (or: pick 3, by its id)
carry 4 to 0 2    # the collector sets rock 4 down at (0, 2) (or: carry nearest to 0 2)
drive_to 6 5
wait 2            # seconds, holding still
return            # back to where the mission started
```

`MISSION=missions/tour.mission ./run3d.sh` runs `mission` in place of `planner`: it sends the
goals, asks the collector for rocks with `/collect` and follows its `/detour`, and prints each
step (`step 2/5: pick nearest`, under `[planner]`, the launch file's name for it). A mistake in the file stops it before anything
starts, with the line (`tour.mission:2: unknown step 'fly'`). `/mission_status` holds the step,
how many there are, running / paused / done / failed / aborted, why, and how many were
skipped. From another terminal:

```bash
# 1 pause, 2 resume, 3 abort
ihrs topic pub /mission_cmd 1 --as f64 --segment /robot_mission_cmd --count 1
```

Paused or aborted, the rover holds where it is; the keyboard can still take over through the
mux. When something goes wrong:

- a pickup the collector gives up on, no rock known (the collector still idle after 5 s), or a
  collector that stopped sending for 5 s: the step is skipped, and the mission goes on;
- tilted 30 degrees or more for 5 s: the mission fails, "tipping, needs help";
- a target inside a rock's margin: done beside the rock, where the planners aim, as on the
  route;
- a drive not done in 30 s plus 10 s per metre, a pickup in 120 s, or a carry in 120 s plus
  10 s per metre to its spot: the mission fails.

A carry is done when the collector says one more rock is set down (see Carrying a rock to a
spot); a carry it gives up on, or a spot it refuses, is skipped like a pickup. Pick spots off
the planners' blocked cells: on the demo's world the ground past x = 2 climbs too steeply, and
each rock set down blocks about 0.6 m around it. `missions/gather.mission` carries two rocks to
(-0.5, -2.5) and (0.5, 2) and comes back; `tests/carry.sh` runs it with the truth (done in
about 110 simulated s).

Waits and time limits count only running time, not paused. When the mission ends `mission`
stays and holds the rover there; Ctrl+C ends it all. `tests/mission.sh` runs the tour (done in
about 90 simulated seconds on the demo's world, with a rock in the bin) and an abort. Not yet:
`scan`, `place x y z` (the arm only drops rocks in the bin), branches or loops; the design is
[docs/design/missions.md](docs/design/missions.md).

With `mission = missions/tour.mission` in a scenario, the tour on seeds 1 to 20, `sensors`, x4,
4 at a time (4 minutes on 8 cores):

```
reached 20 of 20 (100%), median time 105.6 s     # done counts as reached
```

All 20 were done, none failed or tipped (largest pitch 16.9 degrees); 3 skipped their pickup
(seeds 5, 7 and 20) and went on. The slowest took 175 s, against the median's 106.

### Scenarios: many worlds, unattended

One run on one world shows little. `sim3d --seed N` drives on a world drawn from the seed (its
hills, how high the ridge is and where it ends, its rocks); seed 0 is the demo's. `scenario`
runs the whole 3D stack once on a world, with no window, ends the run, and appends one CSV row:

```bash
build/scenario scenarios/route.scenario seed=7 map=truth   # one run; exit 0 if it reached the end
scripts/sweep.sh scenarios/route.scenario 1 50             # seeds 1 to 50, side by side
```

A scenario file holds `seed`, `map` (`truth` or `sensors`), `speed` (times real time),
`time_limit` (simulated seconds), `driver` (`controller` or `rl`, the learned driver below) and
`mission` (a mission file instead of the route, beside the scenario file or from the current
folder; checked before anything starts); `key=value` on the command line overrides it. A run
ends as `reached` (one lap done), with a mission `done` or `mission_failed` (it gave up: a time
limit, or tipping), `tipped` (30 degrees of roll or pitch), `timeout`, or `failed` (a program
the stack needs gave up). The row has the time, the distance driven, the metres climbed, the
largest roll and pitch, the decisions each planner won, how often the winner changed, the
restarts, the driver, and for a mission the steps done and skipped, and how many of those for
want of a rock. `sweep.sh` counts `done`
as reaching the end. `scenario` will not append to a CSV whose header has other columns (an
older version's): it stops before the run, and asks for a new file. Each run has its own topics, so runs do not meet.

A nightly CI job (`.github/workflows/nightly.yml`) sweeps seeds 1 to 20 and fails when fewer
than 18 reach the end (`MIN_REACHED=18 scripts/sweep.sh ...`); the CSV is kept with each run.

Seeds 1 to 50 on `sensors` at x4, 4 at a time (5 minutes on 8 cores):

```
reached 50 of 50 (100%), median time 49.3 s
```

The first sweep (seeds 1 to 8) reached the end on only 6, and the misses were two problems
worth fixing. On seeds 3 and 8 a route corner lay inside a rock's margin, where the planners
never let the rover stand: the rover waited for a path until the time ran out. The planners now
aim at the nearest spot it can stand on, and drawn worlds keep rocks 0.8 m off the corners. On
seed 14 `sim3d` refused a sound world because a rock sat where it checks the ground. Open: seed
2 tipped over once in three runs, with 4 runs at once; alone it reaches the end. See
[docs/design/scenarios.md](docs/design/scenarios.md).

### The learned driver

`rl_driver` drives the rover with a small neural network instead of `controller`'s rule: from
a 9 × 9 patch of the height map ahead, its tilt, gyro, speed and the path, it chooses speed and
turn 20 times a second. The planners and the arbiter still choose the path. Choose it with
`driver`:

```bash
./run3d.sh driver=rl_driver                                   # on screen
build/scenario scenarios/route.scenario seed=7 driver=rl     # one run; the CSV says which driver
```

It was trained for 15 minutes on a laptop, in Python, on the very worlds `sim3d` drives in
(seeds 1000–1199), and is judged on seeds 1–50, which it never saw. Both drivers, `sensors`,
x4, 4 at a time:

| | Reached the end | Median time | Median worst tilt | Largest tilt |
|---|---|---|---|---|
| `controller` | 50 of 50 | 49.0 s | 12.3° | 24.5° |
| `rl_driver` | 50 of 50 | 41.2 s | 12.1° | 13.5° |

It is faster on 48 of the 50 worlds. Its median tilt is hardly lower, since the route's slopes
set most of it, but its worst moment on any world is 13.5°, where the controller once leaned
24.5°, near the 25° at which it slows to 30%. The network is `policies/rough_ground.txt`
(plain numbers, read by `src/mlp.hpp`). Training it again, and watching its generations race,
is in [training/](training/README.md); none of it is needed to build or run the demo. The
design is [docs/design/rl-driver.md](docs/design/rl-driver.md).

## Run it

You need Linux, GCC 11+ or Clang 14+, CMake 3.21+, and SDL2 for the viewer.

```bash
scripts/get_inhouseros.sh       # builds InHouseROS v0.14.0 into .deps/
cmake -B build && cmake --build build -j
./run.sh                        # Ctrl+C to stop
```

`run.sh` and `run3d.sh` run `ihrs launch` on `launch/robot.launch` and
`launch/rover3d.launch`. Those files list the programs, their order and their settings. A
program that crashes is restarted, and so is one whose watched topic stops beating, which
means it hangs. Every line a program prints gets its name in front, and the launch says when
it starts, stops or restarts one:

```console
$ ihrs launch launch/rover3d.launch map=truth auto=--auto   # what MAP=truth AUTO=1 ./run3d.sh runs
launch: sim3d started (pid 4100)
[mux] 05:16:56.018 info  following the controller
[planner] 05:16:59.858 info  next: waypoint 1, laps done: 0
...
launch: terrain_map stalled: /terrain silent for 3.1s
launch: terrain_map killed by signal 9
launch: terrain_map restarting in 0.5s
```

`tests/launch.sh` checks it: it kills the controller and freezes the mapper, and both come back.

What the programs report (`mux` switching source, the planner's waypoints and detours, rocks
found, the simulator's speed, a rover tilting) goes through the InHouseROS log, with a time and
a level. `IHRS_LOG=debug ./run.sh` shows more, and `IHRS_LOG=warn` only warnings and errors.
The arbiter's decision panel and `teleop`'s status line are not log lines and always show.

`./watch.sh` does the same inside tmux, with the arbiter's decisions in their own pane, the
latest values of every topic, and a `teleop` pane at the bottom.

In another terminal:

```bash
export PATH=$PWD/.deps/install/bin:$PATH
ihrs topic top --as /odom=f64x6    # all topics, live
ihrs topic hz /odom --for 2
ihrs topic echo /odom --as f64x6   # time, x, y, heading, speed, turn rate
ihrs topic pub /teleop 0.3 0 --as f64x2 --segment /robot_teleop   # drive without teleop
```

In `ihrs topic list` and `top`, each topic's publisher is `alive`, `dead`, or `stalled 3.2s`:
running, but its loop has not turned for that long.

`ctest --test-dir build -j8` runs the tests side by side: each test's programs have their own
shared-memory segments (`ROBOT_NS`, set by `tests/ns.sh`), so they do not meet. Only
`drive3d`, which measures rates per real second, runs alone. It checks the steering, the map and each planner's path around the
pillar, drives a lap while the arbiter, the controller, the mux and the simulator are killed
with `kill -9` and restarted, and drives with `teleop` through a pipe. With MuJoCo, it also
drives `sim3d` and checks its topics, its stop without commands and its pause, then lets the
rover drive itself around the ridge to (6, 0), once on the real map and once on what its lidar
saw, never tilting 30 degrees, with `viewer3d` running without a screen, and collects two rocks
through every program: one with `collector --auto`, one on `/collect -1`. Slow builds
(sanitizers) can run these in real time: `SPEED=1 tests/drive3d_route.sh <build folder> sensors`,
`SPEED=1 tests/collect.sh <build folder> truth`. `BOTH=1 tests/collect.sh build sensors` tries
both pickups with the rocks from the lidar; CI leaves it out, as it fails about 1 run in 5.
CI also runs every test built with AddressSanitizer and UBSan, in real time, and fails on any
report from any program, not just on a failing test.

What building this showed about InHouseROS: [docs/findings.md](docs/findings.md).

## License

[MIT](LICENSE)
