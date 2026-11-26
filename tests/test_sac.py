"""SAC baseline on the mock. Evaluation shares the training env (one robot) and must not break training."""

import pytest

pytest.importorskip("stable_baselines3")

from tb3_dreamer.agents.sac import train_sac  # noqa: E402


@pytest.mark.parametrize("schedule", [
    "train_freq: 1\n  gradient_steps: 1",               # update after every step
    "train_freq: [1, episode]\n  gradient_steps: -1",   # update between episodes (configs/sac.yaml)
])
def test_sac_evaluates_on_the_shared_env(tmp_path, schedule):
    cfg = tmp_path / "sac.yaml"
    cfg.write_text(
        "total_steps: 600\neval_every: 150\neval_episodes: 2\ncheckpoint_every: 100000\n"
        f"sac:\n  learning_starts: 100\n  batch_size: 32\n  buffer_size: 1000\n  {schedule}\n"
        "  policy_kwargs:\n    net_arch: [32, 32]\n")
    # The overnight Gazebo run crashed right after its first evaluation ("call reset() before step()").
    logdir = train_sac("configs/env/mock.yaml", str(cfg), env_overrides={"task.max_steps": 40},
                       logdir=tmp_path / "run", device="cpu")
    rows = (logdir / "eval.csv").read_text().splitlines()
    assert rows[0].startswith("step,")
    assert len(rows) - 1 >= 3, rows   # evaluations after steps 150, 300 and 450
    steps = [int(r.split(",")[0]) for r in rows[1:]]
    assert steps == sorted(steps) and steps[0] >= 150
    assert (logdir / "final.zip").exists()
