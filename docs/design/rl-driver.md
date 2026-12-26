# A learned driver for rough ground

Status: built (2026-12-26); all three success goals met (see Result). Step 5 of
[automation and RL](https://github.com/Blacklotus89898/InHouseROS/blob/main/docs/design/rl-and-automation.md),
built on the scenario runner ([scenarios.md](scenarios.md)).

## Why

Today's controller follows the arbiter's path with one hand-written rule for the hills: slow
down linearly between 10° and 25° of tilt, stop at 30° (`slow_down` in `planning.hpp`). It does
not look at the ground ahead, so it cannot take a slope at an angle or ease off before a rock.
A driver that learns from the height map around it could. The goal is a driver that **drives
the same route on worlds it never trained on, about as fast as today's controller, with fewer
close calls**, shown by numbers from the scenario runner.

## Goals

- A Gymnasium environment, in Python, that simulates the exact rover and ground `sim3d` builds.
- A policy trained with PPO on the CPU (8 cores, no GPU) in hours, not days.
- `rl_driver`: a C++ program that runs the trained network and replaces `controller` when
  chosen; the planners and the arbiter still choose the path.
- A comparison on seeds 1–50, both drivers, written in the README.

**Success:** on seeds 1–50, `sensors`, x4, the learned driver
- reaches the end at least 48 times out of 50 (today: 50),
- has a median time within 20% of today's (49.3 s),
- and has a lower median of the worst tilt (`max(max_roll, max_pitch)`) than today's.

Missing the tilt goal but meeting the other two still ships, as a documented result.

## Result

Seeds 1–50, `sensors`, x4, 4 at a time, `scripts/sweep.sh` with `driver = controller` and
`driver = rl`:

| | Reached | Median time | Median worst tilt | Largest tilt |
|---|---|---|---|---|
| controller | 50/50 | 49.0 s | 12.3° | 24.5° |
| rl_driver | 50/50 | 41.2 s | 12.1° | 13.5° |

- Reached at least 48/50: met (50).
- Median time within 20% of today's: met, 16% faster (faster on 48 seeds).
- Lower median worst tilt: met, by 0.2°, close to noise; the route's slopes set most of it. The
  clearer gain is the worst case: 13.5° against 24.5°.

The policy trained 15 minutes on a 4-core laptop (796 000 steps), not hours: it passed the
environment's gate (50/50 reached, none tipped) and more training was not needed.

One lesson for the next learned piece: the environment must see inputs the way the stack sends
them. Training paths had points 0.1 m apart; the planners' can be metres apart. On those the
network read its target 4 m away, outside anything it had seen, and backed up (seed 0: 167 s).
`rl_driver` now resamples the path to 0.1 m (`densify`) before building the observation.

## Non-goals

- End-to-end RL from lidar to wheels, or RL choosing the route.
- The arm and grasping.
- Training on a GPU, MJX, or many machines.
- Python, PyTorch or Gymnasium as a dependency of the demo's build or CI: they live in a
  virtual environment under `training/`, used only to train.
- Showing both drivers at once in the arbiter's panel: later.

## Approaches

1. **Python environment on an exported model (chosen).** `sim3d --dump-model` saves the model
   for a seed, height field included; Python steps it with MuJoCo's own bindings. Thousands of
   steps a second. Cost: the observation and reward are written again in Python; a test checks
   they match the C++ side.
2. **The real `sim3d` over topics.** The exact demo path, but InHouseROS has no Python bindings
   and a whole stack runs at x4 at best: far too slow for millions of steps. Ruled out.
3. **A C++ environment through pybind11.** Reuses `World3d` exactly and is fastest, but brings a
   new build tool and Python linking into the demo's CMake for a speed option 1 does not need.

## Design

### The job

The policy does what `controller --3d` does between the arbiter and the mux: it gets a target point
0.8 m along the chosen path (the lookahead `controller --3d` uses) and sends a `Twist` (speed, turn
rate) to `/cmd_vel_auto`, 20 times a simulated second. Routing, rock margins and waypoints stay with
the planners; the policy decides how to drive to the next point over the ground in front of it.

### Exporting the world

`sim3d --seed N --dump-model <base>` builds the world as today and writes four files, then exits.
It takes the same seeds, so a dumped model is the world `sim3d` would drive in:
- `<base>.mjb`: the model with the height field filled (`mj_saveModel`); Python loads it with
  `mujoco.MjModel.from_binary_path`.
- `<base>.heights`: the true heights, as on `/elevation_true` (160 × 160 float32).
- `<base>.cost`: the planners' costs on those heights, as on `/terrain` with `--source truth`
  (uint8). Training paths keep to cells the planners allow: random paths over the ridge and
  steep hillsides tipped today's own steering rule over in half the episodes.
- `<base>.ctrl`: the controls `sim3d` starts with (float64), without which the arm would start
  unstowed.

### The environment (`training/rover_env.py`)

- **Episode:** a world seed from the training range, the rover at a random drivable spot and
  heading, and a random path from it: a few points 1–3 m apart, so the policy sees the kind of
  target the stack gives it. Succeeds when the rover is within 0.4 m (the route's radius) of
  the path's end; ends on tip-over (tilt ≥ 30°, as the scenario runner counts it) or after 20
  simulated seconds.
- **Step:** one action held for 10 physics steps of 5 ms (20 Hz). The action becomes wheel speeds
  as `sim3d` does it (`kTrack`, `kWheelRadius`, clamped at `kMaxWheelSpeed3d`).
- **Observation** (all in the rover's frame):
  - the target, the point 0.8 m along the path (as `follow` picks it): distance and bearing;
  - the distance to the end of the path (today's controller slows down within 0.53 m of it);
  - roll, pitch, the gyro (3), speed and turn rate;
  - a 9×9 patch of ground heights, 0.25 m apart (2 m square) ahead of the rover's centre,
    relative to the rover's height, rocks included.
- **Action:** speed and turn rate, scaled from [-1, 1] to -0.3..0.8 m/s and -3..3 rad/s:
  today's controller's ranges, plus a little reverse to back off a slope.
- **Reward:** progress along the path each step; a bonus for reaching its end; minus a cost on tilt
  above 10°, growing with it; minus a large cost on tip-over; minus a small cost on changing the
  command abruptly. The weights are the builder's to tune; they are written in the file with a line
  on why.
- **Randomized per episode:** seed, friction, rover mass, motor gain, and noise on the height
  patch and the IMU, so the policy does not learn one world or perfect sensors.

**Seeds:** training uses 1000 and above; seeds 1–50 stay unseen for the comparison.

### Training (`training/train.py`)

PPO from Stable-Baselines3 on PyTorch for CPU, 8 environments side by side, a small MLP (two
layers of 64). It saves checkpoints and logs mean reward and the tip-over rate. At the end
`training/export.py` writes the weights as plain text to `policies/rough_ground.txt`, committed
(a few tens of kB). `training/requirements.txt` pins the versions; `training/README.md` says how
to set up the environment, train and export.

### The driver (`src/rl_driver.cpp`)

- Reads what `controller --3d` reads (the arbiter's path, the goal, `/pose3d`) plus `/imu3d`,
  `/odom` and the elevation map the planners use (true or from the sensors).
- Builds the same observation, runs the MLP with Eigen (no new dependency) and publishes
  `/cmd_vel_auto` at 20 Hz.
- Keeps today's safety rules outside the network: hold still with no fresh path or within the
  hold distance of the goal, stop at 30°.
- `launch/rover3d.launch` gains `driver = controller` in `[set]`; `driver=rl_driver` runs it
  instead. Scenario files gain `driver`, passed to the launch and written as a new last column
  of the CSV.

### Keeping Python and C++ the same

The observation and the network exist twice, so two tests guard them:
- **Observation:** `training/make_parity.py` saves fixed states on seed 0 with the observation
  Python builds; `test_rl_parity` builds them in C++ and compares within 1e-5. (First written
  the other way round; this way the check runs in CI, which has no Python.)
- **Network:** a C++ test runs `policies/rough_ground.txt` on fixed inputs and compares with
  outputs Python saved at export.

The Python tests run with `pytest` in `training/`, not in CI (no Python packages there); the C++
side of both runs in `ctest`.

## Pieces of work

1. `sim3d --dump-model`, the environment and its tests (no training yet).
2. Training and export: the first policy and its numbers.
3. `rl_driver`, the launch and scenario `driver` key, the comparison sweep in the README.

## Left to the builder

The reward weights, the PPO settings, the exact noise and friction ranges, and how long to train
(up to about 4 hours on 8 cores), as long as each is written down with its reason.

## Risks

- **Python 3.14** may not yet have wheels for every package; then the virtual environment uses
  an older Python (3.12), noted in `training/README.md`.
- **Sim-to-stack gap:** the environment's targets are random points, the stack's come from
  planned paths, and the sensor map is noisier than the noise in training. The comparison runs
  on `sensors` to show it; if it fails there, train with heights from a recorded sensor map.
