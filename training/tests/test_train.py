"""train.py keeps one checkpoint per interval: gen_01, gen_02, ... each loadable."""

import json
import subprocess
import sys
from pathlib import Path

from stable_baselines3 import PPO

TRAINING = Path(__file__).resolve().parents[1]


def test_short_run_keeps_numbered_generations(tmp_path):
    subprocess.run([sys.executable, str(TRAINING / "train.py"), "--minutes", "0.4", "--envs", "1",
                    "--every", "8", "--runs", str(tmp_path), "--name", "t"],
                   check=True, capture_output=True, timeout=180)
    gens = sorted(p for p in (tmp_path / "t").iterdir() if p.name.startswith("gen_"))
    assert len(gens) >= 2
    assert [g.name for g in gens] == [f"gen_{i:02d}" for i in range(1, len(gens) + 1)]
    minutes = []
    for g in gens:
        info = json.loads((g / "info.json").read_text())
        minutes.append(info["minutes"])
        assert info["steps"] > 0
        assert (g / "normalize.pkl").is_file()
        PPO.load(g / "model.zip", device="cpu")
    assert minutes == sorted(minutes) and minutes[0] > 0
    assert (tmp_path / "t" / "model.zip").is_file()  # the latest, as before
