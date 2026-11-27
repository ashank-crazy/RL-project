"""Helpers in tb3_dreamer/dreamer/train.py that need no DreamerV3."""

from tb3_dreamer.dreamer.train import resolve_checkpoint


def test_resolve_checkpoint_from_a_run_or_ckpt_dir(tmp_path):
    agent = tmp_path / "run" / "ckpt" / "agent"
    (agent / "20261126T124251F056188").mkdir(parents=True)
    (agent / "latest").write_text("20261126T124251F056188\n")
    want = str(agent / "20261126T124251F056188")
    assert resolve_checkpoint(tmp_path / "run") == want          # the run's logdir
    assert resolve_checkpoint(agent) == want                     # its ckpt/agent directory
    assert resolve_checkpoint(want) == want                      # a checkpoint folder is kept as it is
