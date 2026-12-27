# Carry: the arm sets a rock down where it is told

Status: built (2026-12-27); see Result. Follows [missions](missions.md), whose non-goals named
`place x y z` as new arm work.

## Why

Today every rock the arm picks goes into the bin. A mission that gathers rocks somewhere (a
drop zone, a cairn) needs the rover to carry one and put it down on the ground at a spot.

## Goals

- `/carry` (f64x3: rock, x, y; rock -1 the nearest): the collector picks the rock as for
  `/collect`, then drives to (x, y) holding it, sets it down there, opens and folds the arm.
- A mission step `carry nearest to x y` or `carry <id> to x y`, done when the rock is set down.
- The rock ends within 0.3 m of (x, y), on the ground, not in the bin.
- `/collector` counts rocks set down (`placed`, in place of `pad`).

## Result

- `test_collect_sim`: three rock sizes (6, 8 and 12 cm) carried in MuJoCo end 1.6 to 3.2 cm
  from the spot, on the ground, none in the bin.
- `tests/carry.sh` (demo world, truth): `missions/gather.mission` sets both rocks down and is
  done in about 110 simulated s.
- Sweep, seeds 1 to 20, x4, `missions/gather.mission` (wait 3, two carries, return):

  | map | both rocks set down | done with a step skipped | failed (time limit) | tipped |
  |---|---|---|---|---|
  | truth | 12 | 4 | 3 | 1 |
  | sensors | 3 | 10 | 6 | 1 |

  The failures seen are in the pickup, not the carry: the rover backs off a rock again and again
  without lining up (seed 6, truth), or the lidar's places for a rock jump (seed 5, sensors).
  The mission's limit for a carry (120 s plus 10 s per metre) runs out while the collector is
  still on its retries (3 tries of up to 60 s each), so the mission fails instead of skipping
  the step; a pick has the same mismatch.

Lessons:

- The spots matter: one in a slope's or a rock's margin is refused, and on drawn worlds fixed
  spots often are (the skipped steps above). The first spots tried, (2, ±0.8) on the demo
  world, were both in the margin of the slope past x = 2.
- `nearest` at the very start of a mission finds no rock with the lidar, which has seen none
  yet: `gather.mission` waits 3 s first.

## Non-goals

- A z: the rock goes on the ground; stacking can come later.
- Taking rocks out of the bin, or emptying it (approaches B and C below).
- Setting one down on a slope it would roll off: the spot is the mission writer's choice.

## Approaches

- **A. Carry from the ground to a spot (chosen).** Reuses the pickup up to the lift; new is
  the drive while holding and the lowering. Main risk: a rock slipping on the way.
- B. Unload from the bin: the gripper must find one rock among others in a box the lidar cannot
  see into. Expected flaky.
- C. Tip the bin at a spot: a new joint in the model, not arm work, and no choice of rock.

The user chose A (2026-12-27).

## Design (my calls, for review)

- **Holding on the way:** the arm holds the rock over the bin (the `arm_over_bin()` pose,
  closed). A slip there drops it into the bin, not under a wheel.
- **A slip is not retried:** if the grip is lost on the way (pads under 1 N or the fingers closed
  past 2 cm, for 0.5 s), the carry is given up ("dropped rock N on the way"); the rock is most
  likely in the bin, where nothing can pick it again.
- **The spot is lined up like a rock:** the rover stands 0.5 m short of the spot, facing it,
  with the same back-off and short moves the pickup uses.
- **How low:** the rock's centre goes to the height in the rover's frame it had when gripped,
  plus 2 cm, and the fingers open there. On level ground that is where it lay; on a gentle
  slope the rover tilts with the ground.
- **A spot that cannot be used** (off the map's usable area, or in a rock's margin on the
  planners' map): `/carry` is refused before the pickup, as a rock with no free side is today.
- **Mission:** a carry step has the pick's checks (no rock, the collector gave up, the
  collector stopped) and a limit of 120 s plus 10 s per metre from the rover to the spot.
