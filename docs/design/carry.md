# Carry: the arm sets a rock down where it is told

Status: designed (2026-12-27). Follows [missions](missions.md), whose non-goals named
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
