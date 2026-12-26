"""Trains the driver with PPO on the CPU and saves it under training/runs/<name>/.

Usage: training/.venv/bin/python training/train.py [--minutes M] [--envs N] [--name NAME]
                                                   [--every S] [--runs DIR] [--resume DIR]
Every S seconds (default 120) it also keeps a generation, gen_01/, gen_02/, ...: the model at
that moment, for replay.py to race against the others.
Every few minutes it prints, over the last 100 episodes: how many reached the path's end, how
many tipped over, and the median worst tilt. Then: export.py turns the run into a policy file.

--resume loads the run's model.zip and normalize.pkl, which are pickles: loading one runs code
from it. Resume only runs you made (here, or in your own container), never one you were sent.
The policy file the demo uses (policies/*.txt) is plain numbers, so the robot never unpickles.
"""
import argparse
import collections
import json
import math
import time
from pathlib import Path

import numpy as np
import torch
from stable_baselines3 import PPO
from stable_baselines3.common.callbacks import BaseCallback
from stable_baselines3.common.vec_env import SubprocVecEnv, VecMonitor, VecNormalize

from rover_env import ROOT, RoverEnv

TRAIN_SEEDS = range(1000, 1200)

# PPO settings: Stable-Baselines3's defaults for continuous control, with a small network
# (two layers of 64, tanh) that runs cheaply in C++.
PPO_SETTINGS = dict(n_steps=1024, batch_size=256, n_epochs=10, learning_rate=3e-4, gamma=0.99,
                    gae_lambda=0.95, clip_range=0.2, ent_coef=0.0,
                    policy_kwargs=dict(net_arch=dict(pi=[64, 64], vf=[64, 64]),
                                       activation_fn=torch.nn.Tanh))


class Progress(BaseCallback):
    """Prints and logs the last 100 episodes; keeps a generation; stops at the deadline."""

    def __init__(self, out, deadline, every=120.0):
        super().__init__()
        self.out, self.deadline, self.every = out, deadline, every
        self.recent = collections.deque(maxlen=100)
        self.last = time.time()
        self.start = time.time()
        self.log = open(out / "progress.csv", "a")
        if self.log.tell() == 0:
            self.log.write("minutes,steps,episodes,reached,tipped,median_max_tilt_deg\n")
        self.episodes = 0
        self.generation = len(list(out.glob("gen_*")))  # a resumed run goes on counting

    def _on_step(self):
        for info in self.locals["infos"]:
            if "episode" in info:
                self.episodes += 1
                self.recent.append((info["reached"], info["tipped"], info["max_tilt"]))
        now = time.time()
        if now - self.last >= self.every or now >= self.deadline:
            self.last = now
            self.report(now)
            self.save()
            self.keep_generation(now)
        return now < self.deadline

    def report(self, now):
        if not self.recent:
            return
        r = np.array(self.recent, float)
        row = (f"{(now - self.start) / 60:.1f},{self.num_timesteps},{self.episodes},"
               f"{r[:, 0].mean():.2f},{r[:, 1].mean():.2f},{math.degrees(np.median(r[:, 2])):.1f}")
        self.log.write(row + "\n")
        self.log.flush()
        print(row, flush=True)

    def save(self, into=None):
        into = into or self.out
        self.model.save(into / "model.zip")
        self.model.get_env().save(str(into / "normalize.pkl"))

    def keep_generation(self, now):
        self.generation += 1
        gen = self.out / f"gen_{self.generation:02d}"
        gen.mkdir(exist_ok=True)
        self.save(gen)
        info = {"minutes": round((now - self.start) / 60, 2), "steps": self.num_timesteps}
        (gen / "info.json").write_text(json.dumps(info) + "\n")


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--minutes", type=float, default=60)
    p.add_argument("--envs", type=int, default=8)
    p.add_argument("--name", default=time.strftime("%Y%m%d-%H%M%S"))
    p.add_argument("--every", type=float, default=120, help="seconds between generations")
    p.add_argument("--runs", type=Path, default=ROOT / "training" / "runs")
    p.add_argument("--resume", type=Path)
    args = p.parse_args()
    torch.set_num_threads(1)  # the environments use the cores

    out = args.runs / args.name
    out.mkdir(parents=True, exist_ok=True)
    warm = RoverEnv(seeds=TRAIN_SEEDS)
    for s in TRAIN_SEEDS:  # export every world once, before the workers race to do it
        warm.load(s)
    del warm

    env = SubprocVecEnv([lambda: RoverEnv(seeds=TRAIN_SEEDS) for _ in range(args.envs)])
    env = VecMonitor(env, info_keywords=("reached", "tipped", "max_tilt"))
    if args.resume:
        env = VecNormalize.load(str(args.resume / "normalize.pkl"), env)
        model = PPO.load(args.resume / "model.zip", env=env, device="cpu")
    else:
        env = VecNormalize(env, norm_obs=True, norm_reward=True, clip_obs=10.0)
        model = PPO("MlpPolicy", env, device="cpu", seed=0, verbose=0, **PPO_SETTINGS)
    print(f"training into {out} for {args.minutes} min on {args.envs} environments", flush=True)
    print("minutes,steps,episodes,reached,tipped,median_max_tilt_deg", flush=True)
    progress = Progress(out, time.time() + args.minutes * 60, every=args.every)
    model.learn(total_timesteps=10**12, callback=progress, reset_num_timesteps=not args.resume)
    progress.save()
    env.close()


if __name__ == "__main__":
    main()
