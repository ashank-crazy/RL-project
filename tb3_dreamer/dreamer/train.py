"""DreamerV3 on TurtleBot3NavEnv.

A thin copy of third_party/dreamerv3/dreamerv3/main.py's entry point that
(1) layers configs/dreamer.yaml on top of DreamerV3's configs.yaml and
(2) registers the `tb3_*` task family. Everything else (agent, replay,
logger, run scripts) is DreamerV3's own code, untouched.

    python scripts/train_dreamer.py --configs tb3 tb3_mock cpu debug --logdir runs/{timestamp}_dbg
"""

from __future__ import annotations

import json
import os
import signal
import sys
import threading
import time
from functools import partial as bind
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
DV3 = ROOT / "third_party" / "dreamerv3"
for p in (str(DV3), str(ROOT)):
    if p not in sys.path:
        sys.path.insert(0, p)

OVERLAY = ROOT / "configs" / "dreamer.yaml"


def make_env(config, index, **overrides):
    """DreamerV3's make_env plus the tb3 suite."""
    import dreamerv3.main as dm

    suite, task = config.task.split("_", 1)
    if suite != "tb3":
        return _original_make_env(config, index, **overrides)
    from tb3_dreamer.env.embodied_env import TB3Embodied

    kwargs = dict(config.env.get("tb3", {}))
    kwargs.update(overrides)
    seed = hash((config.seed, index)) % (2 ** 31 - 1)
    env = TB3Embodied(task, seed=seed, **kwargs)
    return dm.wrap_env(env, config)


_original_make_env = None


def load_configs():
    import ruamel.yaml as yaml

    loader = yaml.YAML(typ="safe")
    configs = loader.load((DV3 / "dreamerv3" / "configs.yaml").read_text())
    overlay = loader.load(OVERLAY.read_text()) or {}
    # elements.Config refuses unknown keys, so the tb3 env block must exist in defaults.
    configs["defaults"]["env"]["tb3"] = {"config": "configs/env/mock.yaml"}
    # DreamerV3's run scripts read run.from_checkpoint_regex whenever run.from_checkpoint is set, but its
    # configs.yaml never defines it, so starting from a checkpoint crashed. '' loads every parameter.
    configs["defaults"]["run"].setdefault("from_checkpoint_regex", "")
    # Ours: act with the policy's mean action instead of a sample (eval_only demos; see use_policy_mean).
    configs["defaults"]["run"].setdefault("policy_mean", False)
    # Ours, eval_only demos (tb3_dreamer/dreamer/demo.py): stop after this many complete episodes (0: run.steps
    # only, as DreamerV3 does), and drive the robot back to its start mark at the end.
    configs["defaults"]["run"].setdefault("episodes", 0)
    configs["defaults"]["run"].setdefault("home_at_end", False)
    configs.update(overlay)
    return configs


def resolve_checkpoint(path):
    """Accept a run's logdir, its ckpt/agent directory, or one checkpoint folder; return the checkpoint folder
    (the one holding agent.pkl) that DreamerV3's loader expects."""
    p = Path(path)
    for d in (p / "ckpt" / "agent", p):
        latest = d / "latest"
        if latest.is_file():
            return str(d / latest.read_text().strip())
    return str(p)


def last_step(path) -> int | None:
    """`step` of the last complete line of a jsonl log, or None if there is none yet."""
    try:
        with open(path, "rb") as f:
            f.seek(0, os.SEEK_END)
            f.seek(max(0, f.tell() - 65536))
            lines = f.read().splitlines()
    except OSError:
        return None
    for line in reversed(lines):
        try:
            return int(json.loads(line)["step"])
        except (ValueError, KeyError, TypeError):
            continue   # a line still being written, or one without a step
    return None


class StepLimit:
    """DreamerV3's `parallel` script never reads run.steps: it trains until it is killed.

    `check()` watches the env step in metrics.jsonl. Once it reaches `steps`, it waits for the next agent
    checkpoint (at most `wait_s`) so the final model is on disk, then returns True."""

    def __init__(self, logdir, steps: int, wait_s: float):
        logdir = Path(logdir)
        self.metrics = logdir / "metrics.jsonl"
        self.ckpt_latest = logdir / "ckpt" / "agent" / "latest"
        self.steps, self.wait_s = int(steps), float(wait_s)
        self.reached_at = None
        self.ckpt_before = None

    def _ckpt(self):
        try:
            return self.ckpt_latest.read_text().strip()
        except OSError:
            return None

    def check(self, now: float) -> bool:
        if self.reached_at is None:
            step = last_step(self.metrics)
            if step is None or step < self.steps:
                return False
            self.reached_at, self.ckpt_before = now, self._ckpt()
            print(f"[step limit] env step {step} >= run.steps {self.steps}; stopping after the next checkpoint",
                  flush=True)
            return False
        ckpt = self._ckpt()
        return (ckpt is not None and ckpt != self.ckpt_before) or now - self.reached_at >= self.wait_s


def _interrupt_run(grace_s: float = 120.0):
    """Do what Ctrl-C does to this run: SIGINT to this process and its children (env workers stop the
    robot on the way out). Escalate to SIGTERM if it is still running after `grace_s`."""
    import psutil

    for sig in (signal.SIGINT, signal.SIGTERM):
        for p in psutil.Process().children(recursive=True):
            try:
                p.send_signal(sig)
            except psutil.Error:
                pass
        os.kill(os.getpid(), sig)
        time.sleep(grace_s)


def watch_step_limit(logdir, steps, save_every, poll_s: float = 20.0):
    limit = StepLimit(logdir, int(steps), wait_s=float(save_every) + 120.0)

    def loop():
        while not limit.check(time.monotonic()):
            time.sleep(poll_s)
        print("[step limit] stopping the run", flush=True)
        _interrupt_run()

    threading.Thread(target=loop, name="step-limit", daemon=True).start()


def use_policy_mean():
    """Make DreamerV3 act with the mean of its action distribution instead of a sample.

    DreamerV3's policy samples its action in training and in evaluation alike (agent.py: act = sample(policy)).
    With an entropy bonus and nothing that penalises wiggling, the sampled turn rate keeps changing sign, so the
    robot zigzags towards the goal (seen on the real robot, 2026-11-27). For a demo the mean action drives the
    learned path without that noise. Only for --script eval_only: training needs the sampling to explore, and
    agent.py uses the same helper for its imagined rollouts."""
    import jax
    import dreamerv3.agent as dv3_agent

    dv3_agent.sample = lambda xs: jax.tree.map(lambda x: x.pred(), xs)


def drive_home(config):
    """End of a demo: drive the robot back to the start pose of the run's env config (tb3_dreamer/env/home.py)."""
    import math

    from tb3_dreamer.env.home import go_home

    tb3 = dict(config.env.get("tb3", {}))
    x, y, yaw = go_home(tb3["config"], tb3.get("overrides"))
    print(f"[home] robot back at x {x:+.3f} m, y {y:+.3f} m, heading {math.degrees(yaw):+.1f} deg", flush=True)


def main(argv=None):
    global _original_make_env
    import elements
    import embodied
    import portal
    import dreamerv3.main as dm
    from dreamerv3.agent import Agent

    _original_make_env = dm.make_env
    dm.make_env = make_env  # make_agent() looks this name up at call time

    [elements.print(line) for line in Agent.banner]
    configs = load_configs()
    parsed, other = elements.Flags(configs=["defaults"]).parse_known(argv)
    config = elements.Config(configs["defaults"])
    for name in parsed.configs:
        config = config.update(configs[name])
    config = elements.Flags(config).parse(other)
    config = config.update(logdir=config.logdir.format(timestamp=elements.timestamp()))
    if config.run.from_checkpoint:
        ckpt = resolve_checkpoint(config.run.from_checkpoint)
        print("Starting from checkpoint:", ckpt)
        config = config.update({"run.from_checkpoint": ckpt})
    if config.run.policy_mean:
        if config.script != "eval_only":
            raise SystemExit("--run.policy_mean is for --script eval_only: training needs sampled actions")
        use_policy_mean()
        print("Acting with the policy's mean action (no sampling)")
    if (config.run.episodes or config.run.home_at_end) and config.script != "eval_only":
        raise SystemExit("--run.episodes and --run.home_at_end are for --script eval_only demos")

    if "JOB_COMPLETION_INDEX" in os.environ:
        config = config.update(replica=int(os.environ["JOB_COMPLETION_INDEX"]))
    print("Replica:", config.replica, "/", config.replicas)

    logdir = elements.Path(config.logdir)
    print("Logdir:", logdir)
    print("Run script:", config.script)
    if not config.script.endswith(("_env", "_replay")):
        logdir.mkdir()
        config.save(logdir / "config.yaml")
        try:
            from tb3_dreamer.utils.run import git_hash
            (logdir / "git_hash.txt").write(git_hash())
        except Exception:
            pass

    def init():
        elements.timer.global_timer.enabled = config.logger.timer

    portal.setup(
        errfile=config.errfile and logdir / "error",
        clientkw=dict(logging_color="cyan"),
        serverkw=dict(logging_color="cyan"),
        initfns=[init],
        ipv6=config.ipv6,
    )

    args = elements.Config(
        **config.run,
        replica=config.replica,
        replicas=config.replicas,
        logdir=config.logdir,
        batch_size=config.batch_size,
        batch_length=config.batch_length,
        report_length=config.report_length,
        consec_train=config.consec_train,
        consec_report=config.consec_report,
        replay_context=config.replay_context,
    )

    if config.script == "train":
        embodied.run.train(
            bind(dm.make_agent, config),
            bind(dm.make_replay, config, "replay"),
            bind(make_env, config),
            bind(dm.make_stream, config),
            bind(dm.make_logger, config),
            args)
    elif config.script == "train_eval":
        embodied.run.train_eval(
            bind(dm.make_agent, config),
            bind(dm.make_replay, config, "replay"),
            bind(dm.make_replay, config, "eval_replay", "eval"),
            bind(make_env, config),
            bind(make_env, config),
            bind(dm.make_stream, config),
            bind(dm.make_logger, config),
            args)
    elif config.script == "eval_only" and (args.episodes or args.home_at_end):
        from tb3_dreamer.dreamer.demo import eval_episodes

        eval_episodes(
            bind(dm.make_agent, config),
            bind(make_env, config),
            bind(dm.make_logger, config),
            args,
            episodes=int(args.episodes) if args.episodes else 2 ** 62,
            on_finish=bind(drive_home, config) if args.home_at_end else None)
    elif config.script == "eval_only":
        embodied.run.eval_only(
            bind(dm.make_agent, config),
            bind(make_env, config),
            bind(dm.make_logger, config),
            args)
    elif config.script == "parallel":
        watch_step_limit(config.logdir, args.steps, args.save_every)
        embodied.run.parallel.combined(
            bind(dm.make_agent, config),
            bind(dm.make_replay, config, "replay"),
            bind(dm.make_replay, config, "replay_eval", "eval"),
            bind(make_env, config),
            bind(make_env, config),
            bind(dm.make_stream, config),
            bind(dm.make_logger, config),
            args)
    elif config.script == "parallel_env":
        is_eval = config.replica >= args.envs
        embodied.run.parallel.parallel_env(bind(make_env, config), config.replica, args, is_eval)
    elif config.script == "parallel_envs":
        embodied.run.parallel.parallel_envs(bind(make_env, config), bind(make_env, config), args)
    elif config.script == "parallel_replay":
        embodied.run.parallel.parallel_replay(
            bind(dm.make_replay, config, "replay"),
            bind(dm.make_replay, config, "replay_eval", "eval"),
            bind(dm.make_stream, config),
            args)
    else:
        raise NotImplementedError(config.script)


if __name__ == "__main__":
    main()
