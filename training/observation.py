"""What the learned driver sees: a copy of src/rl_observation.hpp, step for step.

The table is in docs/superpowers/plans/2026-12-26-rl-driver.md. Arithmetic is in doubles as in
C++ (Python floats), with float32 only where C++ has floats: the path's points, the grid and the
result. tests/test_rl_parity.cpp checks the two agree.
"""
import math
from typing import NamedTuple

import numpy as np

OBS_SIZE = 92
PATCH = 9
PATCH_STEP = 0.25
LOOKAHEAD = 0.8
MAX_TO_END = 3.0


class Grid(NamedTuple):
    h: np.ndarray  # float32, index j * width + i; NaN: unknown
    origin_x: float
    origin_y: float
    resolution: float
    width: int
    height: int


def norm(x, y):
    return math.sqrt(x * x + y * y)  # as Eigen's norm(), not hypot


def wrap(angle):
    return math.remainder(angle, 2 * math.pi)


def height_at(g, x, y):
    i = math.floor((x - g.origin_x) / g.resolution)
    j = math.floor((y - g.origin_y) / g.resolution)
    if i < 0 or j < 0 or i >= g.width or j >= g.height:
        return math.nan
    return float(g.h[j * g.width + i])


def aim_point(xs, ys, x, y, lookahead):
    """As aim_point() in src/planning.hpp: the first point from the closest on at least
    `lookahead` away, else the last."""
    dist = [norm(float(xs[i]) - x, float(ys[i]) - y) for i in range(len(xs))]
    closest = 0
    for i in range(1, len(xs)):
        if dist[i] < dist[closest]:
            closest = i
    target = closest
    while target + 1 < len(xs) and dist[target] < lookahead:
        target += 1
    return target


def rl_target(path, odom, lookahead=LOOKAHEAD):
    """(distance, bearing, distance to the end) to the point follow() would aim at."""
    xs, ys = path
    x, y, theta = odom[0], odom[1], odom[2]
    if len(xs) == 0:
        return 0.0, 0.0, 0.0
    k = aim_point(xs, ys, x, y, lookahead)
    ax, ay = float(xs[k]) - x, float(ys[k]) - y
    ex, ey = float(xs[-1]) - x, float(ys[-1]) - y
    return norm(ax, ay), wrap(math.atan2(ay, ax) - theta), norm(ex, ey)


def rl_observation(pose, gyro, odom, path, grid):
    """pose: (roll, pitch); gyro: 3 values; odom: (x, y, theta, speed, turn_rate);
    path: (xs, ys) float32 arrays; grid: Grid."""
    o = np.zeros(OBS_SIZE, dtype=np.float32)
    distance, bearing, to_end = rl_target(path, odom)
    o[0] = distance
    o[1] = math.sin(bearing)
    o[2] = math.cos(bearing)
    o[3] = min(to_end, MAX_TO_END)
    o[4], o[5] = pose[0], pose[1]
    o[6], o[7], o[8] = gyro[0], gyro[1], gyro[2]
    o[9], o[10] = odom[3], odom[4]
    x, y, theta = odom[0], odom[1], odom[2]
    own = height_at(grid, x, y)
    if math.isnan(own):
        return o  # nothing known under the rover: every height 0
    c, sn = math.cos(theta), math.sin(theta)
    for r in range(PATCH):
        for col in range(PATCH):
            ahead = -PATCH_STEP + PATCH_STEP * r
            left = 1.0 - PATCH_STEP * col
            h = height_at(grid, x + ahead * c - left * sn, y + ahead * sn + left * c)
            o[11 + PATCH * r + col] = 0.0 if math.isnan(h) else min(max(h - own, -1.0), 1.0)
    return o
