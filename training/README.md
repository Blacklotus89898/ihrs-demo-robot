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
- `train.py`: PPO (Stable-Baselines3) on several environments for a set time; writes
  `training/runs/<name>/` (model, normalization, `progress.csv`).
- `export.py`: turns a run into the plain-text policy file the robot loads
  (`policies/*.txt`, format in its docstring).
- `evaluate.py`: drives a policy file on seeds it never trained on.
- `replay.py`: races a run's generations on one world, in a MuJoCo window.

## Speed and baseline

One environment runs about 470 steps a second on one core (each step is 50 ms of simulated time).

Today's controller's rule (`follow`, with or without `slow_down`), run in the environment for
100 episodes on seeds 1000–1019: reached the end 93–95 times, tipped over twice, median worst
tilt 5.5°. A learned driver should do at least as well here before it goes into the stack.

## Training the driver

```bash
training/.venv/bin/python training/train.py --minutes 15 --envs 8 --name trial
training/.venv/bin/python training/export.py training/runs/trial policies/rough_ground.txt
training/.venv/bin/python training/evaluate.py policies/rough_ground.txt --seeds 1-50
```

`policies/rough_ground.txt` came from exactly that: 15 minutes on a 4-core laptop, 796 000
steps. In the environment, on seeds 1–50 (never trained on), one episode each:

| | Reached the end | Tipped over | Median worst tilt | Median time |
|---|---|---|---|---|
| Learned driver | 50/50 | 0 | 5.1° | 6.3 s |
| Today's rule (`follow`), 100 episodes | 86/100 | 0 | 5.5° | 9.1 s |

The environment is not the full stack: the driver goes into the demo next, and the comparison
that counts is the scenario runner's, on the same seeds.

## Watching it learn

`train.py` keeps a generation every `--every` seconds (`gen_01/`, `gen_02/`, ...). `replay.py`
puts up to eight of them, first and last always, on one world, all from the same spot on the
same route: red is the earliest, green the latest, gold has reached the end, grey has tipped
over. Each rover has its own physics, so they drive through each other.

```bash
training/.venv/bin/python training/train.py --minutes 15 --every 60 --name gens
training/.venv/bin/python training/replay.py training/runs/gens --world 7
MUJOCO_GL=egl training/.venv/bin/python training/replay.py training/runs/gens --png race.png
```

Space pauses, R replays, N goes to the next world; the mouse moves the camera. `--speed 2` plays
at twice real time. `--png` writes one frame (after `--at` seconds) without a window.

## Training on a Proxmox host

A laptop trains this driver in minutes, but longer runs, or several reward settings side by side,
go faster on a bigger machine. `remote/proxmox-lxc.sh` borrows a Proxmox host for that, in a
**throwaway LXC container**: created for the run, deleted after, nothing else on the host
touched. All of it goes through `ssh` to the host and `pct exec`; the container needs no SSH
server and no keys.

```bash
export PVE_HOST=root@<your Proxmox host>
training/remote/proxmox-lxc.sh plan            # read-only: template, next id, sizes
training/remote/proxmox-lxc.sh create          # Debian 12/13, 16 cores, 6 GB cap, DHCP
training/remote/proxmox-lxc.sh setup           # Python, training/, the worlds, pytest
training/remote/proxmox-lxc.sh train 60 big    # 60 minutes, run name "big", in the background
training/remote/proxmox-lxc.sh status big      # its last lines
training/remote/proxmox-lxc.sh fetch big       # back to training/runs/big/
training/remote/proxmox-lxc.sh destroy         # asks you to type the container's id
```

- **Size it to the host:** `CORES` (default 16) is also the number of environments; `MEMORY_MB`
  (default 6144) is a hard cap, with no swap, so a runaway run cannot squeeze the host's other
  guests. Each environment takes about 300 MB.
- **Disk:** `STORAGE` (default `local-lvm`); keep it off slow disks, the run writes little but
  the worlds are 450 MB.
- **Worlds** are copied from `training/worlds/`, so export them here first (a short `train.py`
  run does).
- **The template** must already be on the host (`pveam list local`); the script does not
  download one.
- The container's id is kept in `training/remote/.ct` (not committed) until `destroy`.
