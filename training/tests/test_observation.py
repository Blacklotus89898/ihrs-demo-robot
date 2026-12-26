"""The same cases as "rl observation ok" in tests/test_robot.cpp."""
import math

import numpy as np

from observation import OBS_SIZE, Grid, rl_observation

NAN = float("nan")


def flat():
    return np.full(160 * 160, 0.5, dtype=np.float32)


def grid(h):
    return Grid(h, -8.0, -8.0, 0.1, 160, 160)


def set_cell(h, i, j, v):
    h[j * 160 + i] = v


ALONG_X = (np.float32(0.05) + np.float32(0.5) * np.arange(5, dtype=np.float32),
           np.full(5, 0.05, dtype=np.float32))
POSE = (0.02, -0.01)
GYRO = (0.1, -0.2, 0.3)
START = (0.05, 0.05, 0.0, 0.4, -0.1)
CELL = 11 + 9 * 5 + 2  # 1.0 m ahead, 0.5 m left


def obs(h, odom=START, path=ALONG_X):
    o = rl_observation(POSE, GYRO, odom, path, grid(h))
    assert o.shape == (OBS_SIZE,) and o.dtype == np.float32
    assert not np.isnan(o).any()
    return o


def heights_zero(o, except_=-1):
    return all(o[k] == 0 for k in range(11, OBS_SIZE) if k != except_)


def test_flat_and_target():
    o = obs(flat())
    assert heights_zero(o)
    assert abs(o[0] - 1.0) < 1e-5  # the first point 0.8 m away or more, as follow()
    assert abs(o[1]) < 1e-6 and abs(o[2] - 1.0) < 1e-6
    assert abs(o[3] - 2.0) < 1e-5
    assert o[4] == np.float32(0.02) and o[5] == np.float32(-0.01)
    assert list(o[6:11]) == [np.float32(v) for v in (0.1, -0.2, 0.3, 0.4, -0.1)]


def test_raised_cell_and_turn():
    h = flat()
    set_cell(h, 90, 85, 0.8)
    o = obs(h)
    assert abs(o[CELL] - 0.3) < 1e-6 and heights_zero(o, CELL)
    h = flat()
    set_cell(h, 75, 90, 0.8)
    o = obs(h, odom=(0.05, 0.05, math.pi / 2, 0.4, -0.1))
    assert abs(o[CELL] - 0.3) < 1e-6 and heights_zero(o, CELL)
    assert o[1] < -0.99


def test_unknown_clipped_and_edge():
    h = flat()
    set_cell(h, 90, 85, NAN)
    assert heights_zero(obs(h))
    set_cell(h, 90, 80, 3.0)
    o = obs(h)
    ahead = 11 + 9 * 5 + 4
    assert abs(o[ahead] - 1.0) < 1e-6 and heights_zero(o, ahead)
    set_cell(h, 80, 80, NAN)
    assert heights_zero(obs(h))
    o = obs(flat(), odom=(7.95, 0.05, 0.0, 0.4, -0.1))
    assert heights_zero(o) and o[3] == 3.0


def test_short_paths():
    one = (np.array([0.05], np.float32), np.array([2.05], np.float32))
    o = obs(flat(), path=one)
    assert abs(o[0] - 2.0) < 1e-5 and o[1] > 0.99 and abs(o[3] - 2.0) < 1e-5
    o = obs(flat(), odom=(3.05, 0.05, 0.0, 0.4, -0.1))
    assert abs(o[3] - 1.0) < 1e-5 and abs(o[0] - 1.0) < 1e-5
    empty = (np.zeros(0, np.float32), np.zeros(0, np.float32))
    o = obs(flat(), path=empty)
    assert o[0] == 0 and o[2] == 1 and o[3] == 0
