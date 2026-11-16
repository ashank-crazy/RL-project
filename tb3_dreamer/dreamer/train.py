"""DreamerV3 on TurtleBot3NavEnv.

A thin copy of third_party/dreamerv3/dreamerv3/main.py's entry point that
(1) layers configs/dreamer.yaml on top of DreamerV3's configs.yaml and
(2) registers the `tb3_*` task family. Everything else (agent, replay,
logger, run scripts) is DreamerV3's own code, untouched.

    python scripts/train_dreamer.py --configs tb3 tb3_mock cpu debug --logdir runs/{timestamp}_dbg
"""

from __future__ import annotations

import os
import sys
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
    configs.update(overlay)
    return configs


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
    elif config.script == "eval_only":
        embodied.run.eval_only(
            bind(dm.make_agent, config),
            bind(make_env, config),
            bind(dm.make_logger, config),
            args)
    elif config.script == "parallel":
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
