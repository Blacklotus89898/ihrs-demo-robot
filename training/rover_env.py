"""A Gymnasium environment: the 3D rover driving along a path over a drawn world.

The worlds are sim3d's own (`sim3d --seed N --dump-model`), so the rover, the ground and the
physics are the ones the demo drives in. One step holds an action for 10 physics steps of 5 ms
(20 Hz), as rl_driver will. The design is docs/design/rl-driver.md.
"""
import math
import subprocess
from pathlib import Path

import gymnasium as gym
import mujoco
import numpy as np

from observation import OBS_SIZE, Grid, height_at, norm, rl_observation

ROOT = Path(__file__).resolve().parents[1]

# As in src/rover_model.hpp and src/sim3d.cpp.
WHEEL_RADIUS = 0.12
TRACK = 0.5
MAX_WHEEL_SPEED = 10.0
RIDE_HEIGHT = WHEEL_RADIUS + 0.05  # kWheelRadius + kChassisLift
STEPS_PER_ACTION = 10

# The action [-1, 1] maps onto these: today's controller's ranges, plus a little reverse.
SPEED = (-0.3, 0.8)  # m/s
TURN = (-3.0, 3.0)  # rad/s

TIP = math.radians(30)  # tipped over, as the scenario runner counts it
REACHED = 0.4  # m from the path's end, the route's arrival radius
EPISODE_STEPS = 400  # 20 simulated seconds

# Reward weights, per step unless said otherwise.
W_PROGRESS = 10.0  # per metre of path gained: 0.8 m/s gives 0.4 a step
W_TILT = 5.0  # times (tilt - 10 degrees)^2 in rad: 0.34 at 25 degrees, close to full speed's gain
W_CHANGE = 0.05  # times the squared change of the action: discourages jerky commands
W_TIME = 0.01  # a little each step, so standing still is not free
REACH_BONUS = 10.0  # once, at the path's end
TIP_COST = 20.0  # once: worse than any slow but safe drive is good
FREE_TILT = math.radians(10)

BLOCKED = 254  # kCellBlocked
MARGIN = 0.6  # m kept from blocked cells: the rover's 0.55 m (kRover) plus half a cell, as avoid()


def lerp(a, range_):
    lo, hi = range_
    return lo + (float(a) + 1) * (hi - lo) / 2


def euler(q):
    """Roll, pitch, yaw of a (w, x, y, z) quaternion: euler_of() in src/world3d.hpp."""
    w, x, y, z = q
    roll = math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
    pitch = math.asin(min(max(2 * (w * y - z * x), -1.0), 1.0))
    yaw = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
    return roll, pitch, yaw


def free_cells(cost):
    """Cells the planners would let the rover's centre into: away from every blocked cell by
    MARGIN. Indexed [j, i] like the grid."""
    blocked = cost == BLOCKED
    near = blocked.copy()
    r = int(math.ceil(MARGIN / 0.1))
    n = blocked.shape[0]
    for dj in range(-r, r + 1):
        for di in range(-r, r + 1):
            if di == 0 and dj == 0 or norm(di * 0.1, dj * 0.1) > MARGIN:
                continue
            src = blocked[max(0, -dj):n - max(0, dj), max(0, -di):n - max(0, di)]
            near[max(0, dj):n - max(0, -dj), max(0, di):n - max(0, -di)] |= src
    return ~near


class World:
    """One dumped world: model, starting controls and true heights."""

    def __init__(self, base):
        self.model = mujoco.MjModel.from_binary_path(str(base) + ".mjb")
        self.ctrl = np.fromfile(str(base) + ".ctrl", dtype="<f8")
        heights = np.fromfile(str(base) + ".heights", dtype="<f4")
        self.grid = Grid(heights, -8.0, -8.0, 0.1, 160, 160)
        self.free = free_cells(np.fromfile(str(base) + ".cost", dtype=np.uint8).reshape(160, 160))
        m = self.model
        self.friction = m.geom_friction.copy()
        self.mass = m.body_mass.copy()
        self.gain = m.actuator_gainprm[:4, 0].copy()
        self.bias = m.actuator_biasprm[:4, 2].copy()
        self.gyro = m.sensor_adr[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_SENSOR, "gyro")]
        self.rover = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, "rover")


class RoverEnv(gym.Env):
    metadata = {"render_modes": []}

    def __init__(self, seeds=range(1000, 1200), worlds_dir=ROOT / "training" / "worlds",
                 sim3d=ROOT / "build" / "sim3d", randomize=True):
        self.seeds = list(seeds)
        self.worlds_dir = Path(worlds_dir)
        self.sim3d = Path(sim3d)
        self.randomize = randomize
        self.worlds = {}
        self.observation_space = gym.spaces.Box(-np.inf, np.inf, (OBS_SIZE,), np.float32)
        self.action_space = gym.spaces.Box(-1.0, 1.0, (2,), np.float32)
        self.world = None
        self.data = None

    # The world.

    def load(self, seed):
        if seed not in self.worlds:
            base = self.worlds_dir / f"seed{seed}"
            if not Path(str(base) + ".ctrl").exists():
                self.worlds_dir.mkdir(parents=True, exist_ok=True)
                subprocess.run([str(self.sim3d), "--seed", str(seed), "--dump-model", str(base)],
                               check=True, stdout=subprocess.DEVNULL)
            self.worlds[seed] = World(base)
        return self.worlds[seed]

    def randomize_world(self, w):
        m, rng = w.model, self.np_random
        k = lambda lo, hi: rng.uniform(lo, hi) if self.randomize else 1.0  # noqa: E731
        m.geom_friction[:] = w.friction * k(0.7, 1.3)
        m.body_mass[:] = w.mass
        m.body_mass[w.rover] = w.mass[w.rover] * k(0.85, 1.15)
        gain = k(0.8, 1.2)  # motor strength: a velocity actuator's kv is in both
        m.actuator_gainprm[:4, 0] = w.gain * gain
        m.actuator_biasprm[:4, 2] = w.bias * gain

    def is_free(self, x, y):
        i, j = math.floor((x + 8.0) / 0.1), math.floor((y + 8.0) / 0.1)
        return 0 <= i < 160 and 0 <= j < 160 and bool(self.world.free[j, i])

    def spawn_spot(self):
        """A random free spot whose ground within 0.5 m varies less than 0.1 m."""
        g = self.world.grid
        for _ in range(200):
            x, y = self.np_random.uniform(-6.0, 6.0, 2)
            steps = (-0.5, 0, 0.5)
            around = [height_at(g, x + dx, y + dy) for dx in steps for dy in steps]
            if self.is_free(x, y) and max(around) - min(around) < 0.1:
                return float(x), float(y), max(around)
        raise RuntimeError("no flat spot to start on")

    def leg_is_free(self, ax, ay, bx, by):
        n = max(1, int(norm(bx - ax, by - ay) / 0.1))
        return all(self.is_free(ax + (bx - ax) * t / n, ay + (by - ay) * t / n)
                   for t in range(n + 1))

    def place(self, x, y, z, yaw):
        """As World3d::place_rover, plus the arm already stowed so it does not swing."""
        m, d = self.world.model, self.data
        mujoco.mj_resetData(m, d)
        d.ctrl[:] = self.world.ctrl
        for a in range(4, m.nu):
            d.qpos[m.jnt_qposadr[m.actuator_trnid[a, 0]]] = self.world.ctrl[a]
        d.qpos[0:3] = x, y, z + RIDE_HEIGHT + 0.03
        d.qpos[3:7] = math.cos(yaw / 2), 0, 0, math.sin(yaw / 2)
        mujoco.mj_forward(m, d)

    def make_path(self, x, y, yaw, straight=None):
        """A path as rl_driver sees one (src/rl_observation.hpp's densify; the planners' own can
        have points metres apart): points 0.1 m apart, 1 to 5 legs of 1-3 m, each
        through cells the planners allow (the first leg within 60 degrees of ahead). `straight`:
        one leg that long, straight ahead, allowed or not (for tests)."""
        rng = self.np_random
        corners = [(x, y)]
        heading = yaw
        if straight:
            corners.append((x + straight * math.cos(yaw), y + straight * math.sin(yaw)))
        for _ in range(0 if straight else int(rng.integers(1, 6))):
            for _try in range(20):
                turn, leg = rng.uniform(-1.0, 1.0), rng.uniform(1.0, 3.0)
                (ax, ay), h = corners[-1], heading + turn
                bx, by = ax + leg * math.cos(h), ay + leg * math.sin(h)
                if abs(bx) < 7.5 and abs(by) < 7.5 and self.leg_is_free(ax, ay, bx, by):
                    corners.append((bx, by))
                    heading = h
                    break
            else:
                break  # boxed in: the path ends here
        if len(corners) == 1:  # nowhere to go: a short hop ahead, the episode stays short
            corners.append((x + 0.5 * math.cos(yaw), y + 0.5 * math.sin(yaw)))
        xs, ys = [x], [y]
        for (ax, ay), (bx, by) in zip(corners, corners[1:]):
            n = max(1, int(norm(bx - ax, by - ay) / 0.1))
            for t in range(1, n + 1):
                xs.append(ax + (bx - ax) * t / n)
                ys.append(ay + (by - ay) * t / n)
        return np.array(xs, np.float32), np.array(ys, np.float32)

    # The rover's state, as sim3d publishes it.

    def pose(self):
        return euler(self.data.qpos[3:7])

    def odom(self):
        d = self.data
        _, _, yaw = self.pose()
        rate = d.xmat[self.world.rover].reshape(3, 3) @ d.qvel[3:6]
        speed = d.qvel[0] * math.cos(yaw) + d.qvel[1] * math.sin(yaw)
        return float(d.qpos[0]), float(d.qpos[1]), yaw, float(speed), float(rate[2])

    def tilt(self):
        roll, pitch, _ = self.pose()
        return max(abs(roll), abs(pitch))

    def remaining(self):
        """Path length left from the closest point on."""
        xs, ys = self.path
        x, y = float(self.data.qpos[0]), float(self.data.qpos[1])
        d = np.hypot(xs - x, ys - y)
        k = int(np.argmin(d))
        return float(d[k]) + float(self.length_after[k])

    def observe(self):
        roll, pitch, _ = self.pose()
        g = self.data.sensordata[self.world.gyro:self.world.gyro + 3].copy()
        grid = self.world.grid
        if self.randomize:
            g += self.np_random.normal(0, 0.02, 3)
        o = rl_observation((roll, pitch), g, self.odom(), self.path, grid)
        if self.randomize:  # the sensor map: noisy, with gaps
            patch = o[11:]
            patch += self.np_random.normal(0, 0.02, patch.shape).astype(np.float32)
            patch[self.np_random.random(patch.shape) < 0.05] = 0.0
            np.clip(patch, -1.0, 1.0, out=patch)
        return o

    # Gymnasium.

    def reset(self, seed=None, options=None):
        super().reset(seed=seed)
        options = options or {}
        self.world = self.load(int(self.np_random.choice(self.seeds)))
        self.randomize_world(self.world)
        self.data = mujoco.MjData(self.world.model)
        x, y, z = self.spawn_spot()
        yaw = float(self.np_random.uniform(-math.pi, math.pi))
        self.place(x, y, z, yaw)
        for _ in range(100):  # 0.5 s to land
            mujoco.mj_step(self.world.model, self.data)
        x, y, yaw = self.odom()[:3]
        self.path = self.make_path(x, y, yaw, options.get("straight"))
        xs, ys = self.path
        seg = np.hypot(np.diff(xs), np.diff(ys))
        self.length_after = np.concatenate([np.cumsum(seg[::-1])[::-1], [0.0]])
        self.last = self.remaining()
        self.action = np.zeros(2, np.float32)
        self.steps = 0
        self.max_tilt = self.tilt()
        return self.observe(), self.info(False, False)

    def info(self, reached, tipped):
        return {"reached": reached, "tipped": tipped, "tilt": self.tilt(),
                "max_tilt": self.max_tilt}

    def tilt_rover(self, angle):
        """For tests: rolls the rover by `angle` where it stands."""
        _, _, yaw = self.pose()
        r = np.zeros(4)
        mujoco.mju_euler2Quat(r, np.array([angle, 0.0, yaw]), "XYZ")
        self.data.qpos[3:7] = r
        mujoco.mj_forward(self.world.model, self.data)

    def step(self, action):
        a = np.clip(np.asarray(action, np.float32), -1.0, 1.0)
        speed, turn = lerp(a[0], SPEED), lerp(a[1], TURN)
        wheel = lambda v: np.clip(v / WHEEL_RADIUS, -MAX_WHEEL_SPEED, MAX_WHEEL_SPEED)  # noqa: E731
        left, right = wheel(speed - turn * TRACK / 2), wheel(speed + turn * TRACK / 2)
        self.data.ctrl[0] = self.data.ctrl[2] = left
        self.data.ctrl[1] = self.data.ctrl[3] = right
        for _ in range(STEPS_PER_ACTION):
            mujoco.mj_step(self.world.model, self.data)
        self.steps += 1

        tilt = self.tilt()
        self.max_tilt = max(self.max_tilt, tilt)
        now = self.remaining()
        xs, ys = self.path
        x, y = float(self.data.qpos[0]), float(self.data.qpos[1])
        reached = norm(float(xs[-1]) - x, float(ys[-1]) - y) < REACHED
        tipped = tilt >= TIP
        reward = (W_PROGRESS * (self.last - now) - W_TILT * max(0.0, tilt - FREE_TILT) ** 2
                  - W_CHANGE * float(np.sum((a - self.action) ** 2)) - W_TIME)
        reward += REACH_BONUS if reached else 0.0
        reward -= TIP_COST if tipped else 0.0
        self.last, self.action = now, a
        terminated = reached or tipped
        truncated = not terminated and self.steps >= EPISODE_STEPS
        return self.observe(), float(reward), terminated, truncated, self.info(reached, tipped)
