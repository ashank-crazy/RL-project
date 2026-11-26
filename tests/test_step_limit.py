"""The step limit for DreamerV3's parallel script, which trains until killed. No DreamerV3 needed."""

import json

from tb3_dreamer.dreamer.train import StepLimit, last_step


def _log(path, *steps, partial=False):
    with open(path, "a") as f:
        for s in steps:
            f.write(json.dumps({"step": s, "train/loss": 1.0}) + "\n")
        if partial:
            f.write('{"step": 99')   # a line the logger is still writing


def test_last_step_skips_a_partial_line(tmp_path):
    path = tmp_path / "metrics.jsonl"
    assert last_step(path) is None
    _log(path, 10, 20, partial=True)
    assert last_step(path) == 20


def test_step_limit_waits_for_the_next_checkpoint(tmp_path):
    ckpt = tmp_path / "ckpt" / "agent"
    ckpt.mkdir(parents=True)
    (ckpt / "latest").write_text("A")
    metrics = tmp_path / "metrics.jsonl"
    limit = StepLimit(tmp_path, steps=100, wait_s=60)
    assert not limit.check(0.0)          # no log yet
    _log(metrics, 50)
    assert not limit.check(1.0)
    _log(metrics, 120)
    assert not limit.check(2.0)          # limit reached: wait for a checkpoint newer than "A"
    assert not limit.check(30.0)
    (ckpt / "latest").write_text("B")
    assert limit.check(31.0)


def test_step_limit_gives_up_waiting(tmp_path):
    _log(tmp_path / "metrics.jsonl", 100)
    limit = StepLimit(tmp_path, steps=100, wait_s=60)
    assert not limit.check(0.0)          # no checkpoint at all
    assert not limit.check(59.0)
    assert limit.check(60.0)
