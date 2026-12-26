# Missions: the rover works through a list of steps by itself

Status: built (2026-12-26); see Result. Part B of InHouseROS's
[automation design](https://github.com/Blacklotus89898/InHouseROS/blob/main/docs/design/rl-and-automation.md).

## Why

Today the rover either drives its fixed route (`planner --3d`) or picks rocks near it
(`collector --auto`). A mission says what to do instead: drive here, pick that rock, wait, come
back. It is the last piece of "automation": jobs without anyone at the keyboard, which the
scenario runner can then run on many worlds and score, as it does the route.

## Goals

- A mission is a text file of steps, one per line, `#` comments:
  `drive_to x y`, `pick nearest` or `pick <rock id>`, `wait <s>`, `return` (to where it started).
- `mission <file>` runs it in place of `planner`: `./run3d.sh mission=missions/tour.mission`.
- Status on `/mission_status`: the step, how many, running / paused / done / failed / aborted,
  and why it failed. Each step is also printed.
- Pause, resume and abort from the terminal: `ihrs topic pub /mission_cmd 1|2|3`. Paused, the
  rover holds where it is; the keyboard can still take over through the mux, as today.
- Recovery:
  - pick failed (the collector gave up after its tries): skip the step, go on;
  - tilted 30 degrees or more for 5 s: fail the mission, "tipping, needs help";
  - a step past its time limit (drive_to: 30 s + 10 s per metre; pick: 120 s): fail it.
- The scenario runner runs missions: `mission = file` in a scenario; outcome `done` when all
  steps finish, a CSV column for steps finished; `sweep.sh` as before.

## Result

`missions/tour.mission` on seeds 1–20, `sensors`, x4, 4 at a time: done 20 of 20, median
105.6 s (82 to 175 s), none failed, tipped or restarted, largest pitch 16.9 degrees. 3 runs
skipped their pickup (seeds 5, 7, 20): the collector gave up or knew no rock (the row does not
say which) and the mission went on, as designed.

Lessons from building it:

- A `pick` right after a `drive_to` kept the drive's goal; each step now aims anew.
- A one-shot `ihrs topic pub` can be gone before a subscriber reads it: `/mission_cmd` is read
  with `Start::Latest`, as `/collect` already was.
- A goal moved under the same waypoint number is driven on the old path for up to a second
  (the controller's freshness check): every goal gets a number of its own.

## Non-goals (now)

- `scan` and `place x y z`: the lidar always scans, and the collector only drops rocks in the
  bin; putting one elsewhere is new arm work.
- Backing off and replanning on no path: the planners replan every second; a step that gets
  nowhere fails on its time limit.
- Branches, loops, behaviour trees: a plain list until a mission needs more.
- Changing a mission while it runs: abort it and start another.

## Approaches

1. **A `mission` program that publishes `/goal`, in place of `planner`** (chosen). It follows
   `/detour` as the planner does, so `pick` works through the collector unchanged (`/collect`).
   The logic sits in `src/mission.hpp` as a class with `step(input) -> output`, like `Collector`,
   so tests drive it without processes.
2. Teach `planner` to read a mission: one program fewer, but the route, detours and missions in
   one file, and planner's tests would carry all of it.
3. Use InHouseROS's FSM library (`ihrs::algo::decision`): the design suggested it, but the steps
   run in order with no branching, and the collector next to it is a plain enum; a list and an
   index say the same with less.
