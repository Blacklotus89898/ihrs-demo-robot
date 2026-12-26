"""Writes tests/data/rl_parity.txt: fixed inputs on seed 0 and the observation Python builds for
each, then observations and the actions policies/rough_ground.txt gives for them (export.py's
forward pass). tests/test_rl_parity.cpp computes both again in C++ and must agree. Run it again
(and commit the file) whenever observation.py, src/rl_observation.hpp, the policy file or
src/mlp.hpp changes.

Usage: training/.venv/bin/python training/make_parity.py
"""
import math
from pathlib import Path

import numpy as np

from export import load_policy, policy_act
from observation import rl_observation
from rover_env import ROOT, RoverEnv

CASES = 20
POLICY = "policies/rough_ground.txt"
OUTLIERS = 10  # raw observations far outside the training statistics: the clip must match


def main():
    env = RoverEnv(seeds=[0], randomize=False)
    grid = env.load(0).grid
    rng = np.random.default_rng(2026)
    lines = [str(CASES)]
    observations = []
    for k in range(CASES):
        x, y = rng.uniform(-7.5, 7.5, 2)
        if k == 0:
            x, y = 7.95, -7.95  # at the map's corner: most of the patch is off it
        if k == 1:
            x, y = 4.0, 2.0  # 0.5 m from a rock of the demo's world (4.5, 2.0), 0.4 m high
        z, roll, pitch, yaw = rng.uniform(0.2, 1.5), *rng.uniform(-0.4, 0.4, 2), rng.uniform(-4, 4)
        if k == 1:
            yaw = 0.0  # facing it
        gyro = rng.uniform(-1, 1, 3)
        speed, turn = rng.uniform(-0.3, 0.8), rng.uniform(-3, 3)
        n = int(rng.integers(1, 7))
        xs = (x + np.cumsum(rng.uniform(-1, 1, n))).astype(np.float32)
        ys = (y + np.cumsum(rng.uniform(-1, 1, n))).astype(np.float32)
        o = rl_observation((roll, pitch), gyro, (x, y, yaw, speed, turn), (xs, ys), grid)
        assert not np.isnan(o).any()
        observations.append(o)
        values = [x, y, z, roll, pitch, yaw, *gyro, speed, turn]
        line = " ".join(repr(float(v)) for v in values) + f" {n} "
        line += " ".join(f"{float(a)!r} {float(b)!r}" for a, b in zip(xs, ys))
        lines += [line, " ".join(repr(float(v)) for v in o)]
    policy = load_policy(ROOT / POLICY)
    observations += list(rng.normal(0, 20, (OUTLIERS, len(observations[0]))).astype(np.float32))
    lines.append(f"network {POLICY} {len(observations)}")
    for o in observations:
        lines += [" ".join(repr(float(v)) for v in o),
                  " ".join(repr(float(v)) for v in policy_act(policy, o))]
    out = ROOT / "tests" / "data" / "rl_parity.txt"
    out.write_text("\n".join(lines) + "\n")
    print(f"{CASES} observation and {len(observations)} network cases in {out}")


if __name__ == "__main__":
    main()
