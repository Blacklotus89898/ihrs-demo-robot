"""replay.py: picks generations, races them from one start, draws them."""

import json
import os

import numpy as np
import pytest
from stable_baselines3 import PPO
from stable_baselines3.common.vec_env import DummyVecEnv, VecNormalize

from replay import Race, load_generations, pick, render_png
from rover_env import RoverEnv
from train import PPO_SETTINGS

os.environ.setdefault("MUJOCO_GL", "egl")


def test_pick_keeps_first_and_last_evenly():
    assert pick(3, 8) == [0, 1, 2]
    got = pick(15, 8)
    assert len(got) == 8 and got[0] == 0 and got[-1] == 14
    assert got == sorted(set(got))
    assert pick(1, 8) == [0]


@pytest.fixture(scope="module")
def run(tmp_path_factory):
    """A run folder with two untrained generations (different seeds, so they drive differently)."""
    out = tmp_path_factory.mktemp("run")
    for i, minutes in ((1, 1.0), (2, 2.0)):
        env = VecNormalize(DummyVecEnv([lambda: RoverEnv(seeds=[3], randomize=False)]))
        model = PPO("MlpPolicy", env, device="cpu", seed=i, **PPO_SETTINGS)
        gen = out / f"gen_{i:02d}"
        gen.mkdir()
        model.save(gen / "model.zip")
        env.save(str(gen / "normalize.pkl"))
        (gen / "info.json").write_text(json.dumps({"minutes": minutes, "steps": 1000 * i}))
    return out


def test_generations_load_in_order_with_labels(run):
    gens = load_generations(run)
    assert [g.label for g in gens] == ["gen 1 (1 min)", "gen 2 (2 min)"]
    assert all(g.label.isascii() for g in gens)  # MuJoCo's font has nothing else


def test_every_rover_starts_from_the_same_spot_on_the_same_path(run):
    race = Race(load_generations(run), world=3, seed=5)
    a, b = race.rovers
    np.testing.assert_array_equal(a.env.data.qpos, b.env.data.qpos)
    np.testing.assert_array_equal(a.env.path[0], b.env.path[0])
    assert all(r.status == "driving" for r in race.rovers)


def test_a_race_is_repeatable_and_ends(run):
    def finish():
        race = Race(load_generations(run), world=3, seed=5)
        while race.step():
            pass
        return [(r.status, r.env.data.qpos[:3].copy()) for r in race.rovers]

    first, second = finish(), finish()
    for (s1, q1), (s2, q2) in zip(first, second):
        assert s1 == s2 and s1 in ("reached", "tipped", "timeout")
        np.testing.assert_array_equal(q1, q2)


def test_only_rovers_are_drawn_per_generation(run):
    import mujoco

    from replay import draw
    race = Race(load_generations(run), world=3, seed=5)
    m = race.model
    scene = mujoco.MjvScene(m, maxgeom=5000)
    draw(scene, race)
    rover = race.rovers[0].env.world.rover
    for k in range(scene.ngeom):
        g = scene.geoms[k]
        if g.objtype == mujoco.mjtObj.mjOBJ_GEOM and g.rgba[3] > 0:
            assert m.body_rootid[m.geom_bodyid[g.objid]] == rover, f"geom {g.objid} is not the rover"


def test_png_shows_the_race(run, tmp_path):
    race = Race(load_generations(run), world=3, seed=5)
    for _ in range(20):
        race.step()
    path = tmp_path / "race.png"
    render_png(race, path, width=320, height=240)
    data = path.read_bytes()
    assert data[:8] == b"\x89PNG\r\n\x1a\n"
