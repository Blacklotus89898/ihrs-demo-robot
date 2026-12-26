# Training a driver for rough ground

Python, outside the demo's build: nothing here is needed to build, test or run the demo. The
design is [docs/design/rl-driver.md](../docs/design/rl-driver.md).

## Set up

Build the demo first (`sim3d` exports the worlds), then, from the repository's root:

```bash
python3 -m venv training/.venv
training/.venv/bin/pip install -r training/requirements.txt \
  --extra-index-url https://download.pytorch.org/whl/cpu   # PyTorch without CUDA
training/.venv/bin/pytest training/tests
```

Tested with Python 3.14 on Linux.

## What is here

- `observation.py`: what the driver sees, a copy of `src/rl_observation.hpp` (92 numbers: the
  point it aims at, tilt, gyro, speed and a 9 × 9 patch of heights ahead).
- `rover_env.py`: a Gymnasium environment. Each episode takes a world (seeds 1000–1199 by
  default; 1–50 are kept for the comparison), puts the rover on a flat free spot and gives it a
  path through cells the planners would allow. It ends at the path's end, at 30° of tilt or
  after 20 simulated seconds. Worlds are exported on first use to `training/worlds/` with
  `sim3d --dump-model`. Delete that folder after changing the terrain code (`src/terrain.hpp`,
  `src/rover_model.hpp`): the worlds there are not exported again by themselves.

## Speed and baseline

One environment runs about 470 steps a second on one core (each step is 50 ms of simulated time).

Today's controller's rule (`follow`, with or without `slow_down`), run in the environment for
100 episodes on seeds 1000–1019: reached the end 93–95 times, tipped over twice, median worst
tilt 5.5°. A learned driver should do at least as well here before it goes into the stack.
