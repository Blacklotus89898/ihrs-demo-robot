"""Races a run's generations on one world: watch what training taught the driver.

    training/.venv/bin/python training/replay.py training/runs/<name> [--world 7] [--speed 1]
    training/.venv/bin/python training/replay.py training/runs/<name> --png race.png

One window, one terrain, one rover per generation (gen_01/, gen_02/, ... from train.py; up to 8,
first and last always), all from the same spot on the same route. Each has its own physics, so
they drive through each other. Colour goes from red (earliest) to green (latest); a rover turns
gold when it reaches the end and grey when it tips over. Keys: space pauses, R replays, N goes to
the next world; the mouse moves the camera as in any MuJoCo viewer.

Seeds 1-50 are worlds the driver never trained on. Loading a run unpickles it: replay only your
own runs (see train.py).
"""

import argparse
import colorsys
import json
import struct
import tempfile
import time
import zlib
from dataclasses import dataclass
from pathlib import Path

import mujoco
import numpy as np

from export import export, load_policy, policy_act
from observation import height_at
from rover_env import STEPS_PER_ACTION, RoverEnv

KEEP = 8
GOLD = (1.0, 0.8, 0.1, 1.0)
GREY = (0.45, 0.45, 0.45, 1.0)
ROUTE = (0.2, 0.6, 1.0, 0.8)


@dataclass
class Generation:
    label: str
    policy: dict


def pick(n, keep=KEEP):
    """Up to `keep` of n generations, evenly spread, the first and the last always."""
    if n <= keep:
        return list(range(n))
    return sorted({round(i * (n - 1) / (keep - 1)) for i in range(keep)})


def load_generations(run, keep=KEEP):
    from stable_baselines3 import PPO
    from stable_baselines3.common.vec_env import DummyVecEnv, VecNormalize

    dirs = sorted(Path(run).glob("gen_*"))
    if not dirs:
        raise SystemExit(f"{run}: no gen_* folders (train with this train.py to keep them)")
    gens = []
    with tempfile.TemporaryDirectory() as tmp:
        for i in pick(len(dirs), keep):
            d = dirs[i]
            env = VecNormalize.load(str(d / "normalize.pkl"),
                                    DummyVecEnv([lambda: RoverEnv(seeds=[1], randomize=False)]))
            export(PPO.load(d / "model.zip", device="cpu"), env, Path(tmp) / "p.txt")
            minutes = json.loads((d / "info.json").read_text())["minutes"]
            gens.append(Generation(f"gen {int(d.name[4:])} ({minutes:.0f} min)",
                                   load_policy(Path(tmp) / "p.txt")))
    return gens


class Rover:
    def __init__(self, generation, world, seed):
        self.generation = generation
        self.env = RoverEnv(seeds=[world], randomize=False)
        self.obs, _ = self.env.reset(seed=seed)  # same seed: same spot, heading and route
        self.status = "driving"

    def step(self):
        self.obs, _, terminated, truncated, info = self.env.step(
            policy_act(self.generation.policy, self.obs))
        if info["reached"]:
            self.status = "reached"
        elif info["tipped"]:
            self.status = "tipped"
        elif truncated:
            self.status = "timeout"


class Race:
    def __init__(self, generations, world, seed=0):
        self.world, self.seed = world, seed
        self.rovers = [Rover(g, world, seed) for g in generations]
        first = self.rovers[0].env
        self.model = first.world.model
        self.stage = mujoco.MjData(self.model)  # the terrain, with its own rover out of sight
        self.stage.qpos[:] = first.data.qpos
        self.stage.qpos[2] = -100.0
        mujoco.mj_forward(self.model, self.stage)
        self.seconds_per_step = STEPS_PER_ACTION * self.model.opt.timestep

    def step(self):
        """Moves every rover still driving one step; False once all have finished."""
        for r in self.rovers:
            if r.status == "driving":
                r.step()
        return any(r.status == "driving" for r in self.rovers)

    def centre(self):
        driving = [r for r in self.rovers if r.status == "driving"] or self.rovers
        return np.mean([r.env.data.qpos[:3] for r in driving], axis=0)


def colour(i, n, status):
    if status == "reached":
        return GOLD
    if status == "tipped":
        return GREY
    hue = 0.33 * i / max(1, n - 1)  # red to green
    return (*colorsys.hsv_to_rgb(hue, 0.85, 0.95), 1.0)


def _new_geom(scene):
    if scene.ngeom >= scene.maxgeom:
        return None
    scene.ngeom += 1
    return scene.geoms[scene.ngeom - 1]


def draw(scene, race):
    """Adds the route and every rover, coloured by generation, to a scene."""
    rover_env = race.rovers[0].env
    xs, ys = rover_env.path
    pts = [np.array([x, y, height_at(rover_env.world.grid, x, y) + 0.03])
           for x, y in zip(xs[::3], ys[::3])]
    for a, b in zip(pts, pts[1:]):
        g = _new_geom(scene)
        if g is None:
            break
        mujoco.mjv_initGeom(g, mujoco.mjtGeom.mjGEOM_CAPSULE, np.zeros(3), np.zeros(3),
                            np.eye(3).ravel(), np.array(ROUTE, np.float32))
        mujoco.mjv_connector(g, mujoco.mjtGeom.mjGEOM_CAPSULE, 0.02, a, b)

    opt, pert = mujoco.MjvOption(), mujoco.MjvPerturb()
    n = len(race.rovers)
    for i, r in enumerate(race.rovers):
        start = scene.ngeom
        mujoco.mjv_addGeoms(r.env.world.model, r.env.data, opt, pert,
                            mujoco.mjtCatBit.mjCAT_DYNAMIC, scene)
        rgba = colour(i, n, r.status)
        m, rover = r.env.world.model, r.env.world.rover
        for k in range(start, scene.ngeom):
            g = scene.geoms[k]
            ours = (g.objtype == mujoco.mjtObj.mjOBJ_GEOM
                    and m.body_rootid[m.geom_bodyid[g.objid]] == rover)
            g.rgba[:] = rgba if ours else (0, 0, 0, 0)  # loose objects: the stage shows them
        if scene.ngeom > start:  # the label floats over the rover
            g = _new_geom(scene)
            if g is not None:
                mujoco.mjv_initGeom(g, mujoco.mjtGeom.mjGEOM_SPHERE, np.full(3, 0.001),
                                    r.env.data.qpos[:3] + [0, 0, 0.6 + 0.15 * i],  # stacked
                                    np.eye(3).ravel(),
                                    np.array([0, 0, 0, 0], np.float32))
                g.label = r.generation.label


def aim(camera, race, distance=5.0):
    camera.lookat[:] = race.centre()
    camera.distance = distance
    camera.elevation = -30


def write_png(path, rgb):
    h, w, _ = rgb.shape
    raw = b"".join(b"\x00" + rgb[y].tobytes() for y in range(h))

    def chunk(kind, data):
        return (struct.pack(">I", len(data)) + kind + data
                + struct.pack(">I", zlib.crc32(kind + data) & 0xFFFFFFFF))

    Path(path).write_bytes(b"\x89PNG\r\n\x1a\n"
                           + chunk(b"IHDR", struct.pack(">IIBBBBB", w, h, 8, 2, 0, 0, 0))
                           + chunk(b"IDAT", zlib.compress(raw, 6)) + chunk(b"IEND", b""))


def render_png(race, path, width=1280, height=720):
    renderer = mujoco.Renderer(race.model, height, width)
    camera = mujoco.MjvCamera()
    aim(camera, race)
    camera.azimuth = 135
    renderer.update_scene(race.stage, camera)
    draw(renderer.scene, race)
    write_png(path, renderer.render())
    renderer.close()


def watch(run, world, speed):
    import mujoco.viewer

    gens = load_generations(run)
    while world is not None:
        world = watch_world(gens, world, speed, mujoco.viewer)


def watch_world(gens, world, speed, viewer_module):
    """One window on one world; returns the next world's seed, or None when closed."""
    keys = {"pause": False, "restart": False, "next": False}

    def on_key(code):
        if code == 32:
            keys["pause"] = not keys["pause"]
        elif code == ord("R"):
            keys["restart"] = True
        elif code == ord("N"):
            keys["next"] = True

    race = Race(gens, world)
    print(f"world {world}: " + ", ".join(g.label for g in gens))
    with viewer_module.launch_passive(race.model, race.stage, key_callback=on_key,
                                      show_left_ui=False, show_right_ui=False) as viewer:
        aim(viewer.cam, race)
        reported = False
        while viewer.is_running():
            tick = time.time()
            if keys["next"]:
                return world + 1
            if keys["restart"]:
                keys["restart"], keys["pause"], reported = False, False, False
                race = Race(gens, world)  # the same terrain: the window's stays right
            if not keys["pause"] and not race.step() and not reported:
                reported = True
                print("  " + ", ".join(f"{r.generation.label}: {r.status}" for r in race.rovers))
            with viewer.lock():
                viewer.user_scn.ngeom = 0
                draw(viewer.user_scn, race)
                viewer.cam.lookat[:] = race.centre()
            viewer.sync()
            time.sleep(max(0.0, race.seconds_per_step / speed - (time.time() - tick)))
    return None


def main():
    p = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    p.add_argument("run", type=Path)
    p.add_argument("--world", type=int, default=7, help="world seed (1-50 never trained on)")
    p.add_argument("--speed", type=float, default=1.0, help="times real time")
    p.add_argument("--png", type=Path, help="write one frame after --at seconds, no window")
    p.add_argument("--at", type=float, default=4.0)
    args = p.parse_args()
    if args.png:
        race = Race(load_generations(args.run), args.world)
        for _ in range(round(args.at / race.seconds_per_step)):
            race.step()
        render_png(race, args.png)
        print(f"wrote {args.png}: " + ", ".join(
            f"{r.generation.label} {r.status}" for r in race.rovers))
    else:
        watch(args.run, args.world, args.speed)


if __name__ == "__main__":
    main()
