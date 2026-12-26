"""Drives a policy file on worlds in the env and prints how it did.

    training/.venv/bin/python training/evaluate.py policies/rough_ground.txt --seeds 1-50

One episode per seed, no randomization, the action computed from the file exactly as the robot
computes it (export.policy_act). Seeds 1-50 are never trained on (train.py uses 1000-1199).
"""

import argparse
import math
import statistics

from export import load_policy, policy_act
from rover_env import STEPS_PER_ACTION, RoverEnv


def seed_range(text):
    first, _, last = text.partition("-")
    first, last = int(first), int(last or first)
    if last < first:
        raise argparse.ArgumentTypeError(f"empty seed range {text}")
    return range(first, last + 1)


def evaluate(policy, seeds):
    """One episode per seed; returns a list of (reached, tipped, max_tilt_rad, seconds)."""
    results = []
    for seed in seeds:
        env = RoverEnv(seeds=[seed], randomize=False)
        obs, _ = env.reset(seed=seed)
        steps, done = 0, False
        while not done:
            obs, _, terminated, truncated, info = env.step(policy_act(policy, obs))
            steps += 1
            done = terminated or truncated
        seconds = steps * STEPS_PER_ACTION * env.world.model.opt.timestep
        results.append((info["reached"], info["tipped"], info["max_tilt"], seconds))
        env.close()
    return results


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("policy")
    parser.add_argument("--seeds", type=seed_range, default=seed_range("1-50"))
    args = parser.parse_args()
    results = evaluate(load_policy(args.policy), args.seeds)
    n = len(results)
    reached = sum(r[0] for r in results)
    tipped = sum(r[1] for r in results)
    print(f"{args.policy} on seeds {args.seeds.start}-{args.seeds.stop - 1}:")
    print(f"  reached {reached}/{n} ({100 * reached / n:.0f}%), tipped {tipped}/{n}"
          f" ({100 * tipped / n:.0f}%)")
    print(f"  median worst tilt {math.degrees(statistics.median(r[2] for r in results)):.1f} deg,"
          f" median time {statistics.median(r[3] for r in results):.1f} s")


if __name__ == "__main__":
    main()
