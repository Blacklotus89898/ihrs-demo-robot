"""Turns a training run into the plain-text policy file the robot loads.

    training/.venv/bin/python training/export.py training/runs/<name> policies/<name>.txt

The file (one item per line, numbers separated by spaces):

    mlp 1
    obs_mean <92 values>
    obs_std <92 values>
    obs_clip <c>
    layer <rows> <cols> tanh|none
    <rows lines of cols weights>
    <rows biases>
    ... more layers ...

The robot computes x = clip((obs - obs_mean) / obs_std, -c, c), then each layer
y = act(W x + b), then clips the 2 outputs to [-1, 1]: the policy's mean action, no sampling.
Loading a run unpickles its files: export only your own runs (see train.py).
"""

import sys
from pathlib import Path

import numpy as np
import torch

FORMAT = "mlp 1"


def _numbers(values):
    return " ".join(f"{v:.9g}" for v in np.asarray(values, dtype=np.float64).ravel())


def export(model, env, path):
    """Writes model (SB3 PPO with an MLP policy) and env (its VecNormalize) to path."""
    layers = []
    activation = "tanh"
    for module in model.policy.mlp_extractor.policy_net:
        if isinstance(module, torch.nn.Linear):
            layers.append([module, activation])
        elif not isinstance(module, torch.nn.Tanh):
            raise ValueError(f"cannot export a {type(module).__name__} layer")
    layers.append([model.policy.action_net, "none"])
    lines = [FORMAT,
             "obs_mean " + _numbers(env.obs_rms.mean),
             "obs_std " + _numbers(np.sqrt(env.obs_rms.var + env.epsilon)),
             f"obs_clip {env.clip_obs:.9g}"]
    for linear, act in layers:
        w = linear.weight.detach().cpu().numpy()
        b = linear.bias.detach().cpu().numpy()
        lines.append(f"layer {w.shape[0]} {w.shape[1]} {act}")
        lines += [_numbers(row) for row in w]
        lines.append(_numbers(b))
    Path(path).write_text("\n".join(lines) + "\n")


def load_policy(path):
    """Reads a policy file into a dict: mean, std, clip and a list of (W, b, activation)."""
    lines = iter(Path(path).read_text().splitlines())
    if next(lines) != FORMAT:
        raise ValueError(f"{path}: not a '{FORMAT}' policy file")

    def tagged(tag):
        name, *values = next(lines).split()
        if name != tag:
            raise ValueError(f"{path}: expected {tag}, found {name}")
        return np.array(values, dtype=np.float64)

    policy = {"mean": tagged("obs_mean"), "std": tagged("obs_std"),
              "clip": float(tagged("obs_clip")[0]), "layers": []}
    for line in lines:
        tag, rows, cols, act = line.split()
        if tag != "layer" or act not in ("tanh", "none"):
            raise ValueError(f"{path}: bad layer line '{line}'")
        w = np.array([next(lines).split() for _ in range(int(rows))], dtype=np.float64)
        b = np.array(next(lines).split(), dtype=np.float64)
        if w.shape != (int(rows), int(cols)) or b.shape != (int(rows),):
            raise ValueError(f"{path}: layer sizes do not match '{line}'")
        policy["layers"].append((w, b, act))
    return policy


def policy_act(policy, obs):
    """The action for one raw observation, as the robot computes it."""
    x = np.clip((np.asarray(obs, np.float64) - policy["mean"]) / policy["std"],
                -policy["clip"], policy["clip"])
    for w, b, act in policy["layers"]:
        x = w @ x + b
        if act == "tanh":
            x = np.tanh(x)
    return np.clip(x, -1.0, 1.0)


def main():
    if len(sys.argv) != 3:
        sys.exit("usage: export.py <run directory> <policy.txt>")
    from stable_baselines3 import PPO
    from stable_baselines3.common.vec_env import DummyVecEnv, VecNormalize

    from rover_env import RoverEnv

    run = Path(sys.argv[1])
    env = VecNormalize.load(str(run / "normalize.pkl"),
                            DummyVecEnv([lambda: RoverEnv(seeds=[1], randomize=False)]))
    model = PPO.load(run / "model.zip", device="cpu")
    export(model, env, sys.argv[2])
    print(f"wrote {sys.argv[2]}")


if __name__ == "__main__":
    main()
