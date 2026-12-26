import math

import numpy as np
from gymnasium.utils.env_checker import check_env

from rover_env import RoverEnv


def make(**kw):
    return RoverEnv(seeds=range(1000, 1004), **kw)


def test_check_env():
    check_env(make(), skip_render_check=True)


def test_reset_level():
    env = make()
    for s in range(5):
        _, info = env.reset(seed=s)
        assert info["tilt"] < math.radians(5)


def test_forward_progress():
    env = make(randomize=False)
    o, _ = env.reset(seed=1, options={"straight": 2.0})
    start = o[3]
    for _ in range(40):  # 2 s full ahead
        o, _, terminated, _, info = env.step(np.array([1.0, 0.0], np.float32))
        if terminated:
            break
    assert info["reached"] or o[3] < start - 0.5


def test_tip_over_ends():
    env = make(randomize=False)
    env.reset(seed=2)
    env.tilt_rover(math.radians(60))  # 35 springs back to 27 in one step
    _, reward, terminated, _, info = env.step(np.zeros(2, np.float32))
    assert terminated and info["tipped"] and reward < -10


def test_repeatable():
    a, _ = make().reset(seed=7)
    b, _ = make().reset(seed=7)
    assert np.array_equal(a, b)


def test_paths_keep_to_allowed_cells():
    env = make(randomize=False)
    for s in range(10):
        env.reset(seed=s)
        xs, ys = env.path
        assert len(xs) >= 2
        # Boxed in, a start gets a 0.5 m hop (6 points) instead of a path.
        assert all(env.is_free(float(x), float(y)) for x, y in zip(xs, ys)) or len(xs) <= 6
