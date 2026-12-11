"""Demo runs of a trained policy: DreamerV3's eval_only loop, but it ends between episodes and can finish at home.

DreamerV3's embodied.run.eval_only stops once run.steps is reached, usually in the middle of an episode, and
leaves the robot wherever it is (2026-12-01: the course demo ended part-way through goal 3). `eval_episodes`
stops after a number of complete episodes instead (run.steps still caps it, checked only between episodes), and
then runs `on_finish`, e.g. tb3_dreamer.env.home.go_home to drive the robot back to its start mark.
"""

from __future__ import annotations

from collections import defaultdict
from functools import partial as bind

import elements
import embodied


def eval_episodes(make_agent, make_env, make_logger, args, episodes: int, on_finish=None):
    assert args.from_checkpoint
    agent = make_agent()
    logger = make_logger()
    logdir = elements.Path(args.logdir)
    logdir.mkdir()
    print("Logdir", logdir)
    step = logger.step
    usage = elements.Usage(**args.usage)
    epstats = elements.Agg()
    episodes_agg = defaultdict(elements.Agg)
    policy_fps = elements.FPS()
    finished = [0]

    def logfn(tran, worker):   # as in eval_only: episode score and length, and the env's log/ keys
        episode = episodes_agg[worker]
        tran["is_first"] and episode.reset()
        episode.add("score", tran["reward"], agg="sum")
        episode.add("length", 1, agg="sum")
        for key, value in tran.items():
            if key.startswith("log/"):
                episode.add(key + "/avg", value, agg="avg")
                episode.add(key + "/max", value, agg="max")
                episode.add(key + "/sum", value, agg="sum")
        if tran["is_last"]:
            result = episode.result()
            logger.add({"score": result.pop("score"), "length": result.pop("length")}, prefix="episode")
            epstats.add(result)
            finished[0] += 1

    driver = embodied.Driver([bind(make_env, i) for i in range(args.envs)], parallel=(not args.debug))
    driver.on_step(lambda tran, _: step.increment())
    driver.on_step(lambda tran, _: policy_fps.step())
    driver.on_step(logfn)

    cp = elements.Checkpoint()
    cp.agent = agent
    cp.load(args.from_checkpoint, keys=["agent"])

    print(f"Start evaluation: {episodes} episodes (at most {int(args.steps)} steps)")
    policy = lambda *a: agent.policy(*a, mode="eval")  # noqa: E731
    driver.reset(agent.init_policy)
    try:
        # driver(episodes=1) returns as soon as an episode ends; the next episode's reset is only sent by the
        # next call, so stopping here leaves the robot where the episode ended, not part-way into a new one.
        while finished[0] < episodes and step < args.steps:
            driver(policy, episodes=1)
            logger.add(epstats.result(), prefix="epstats")
            logger.add(usage.stats(), prefix="usage")
            logger.add({"fps/policy": policy_fps.result()})
            logger.write()
    finally:
        logger.close()
        driver.close()
    print(f"Evaluation done: {finished[0]} episodes, {int(step)} steps")
    if on_finish is not None:
        on_finish()
    return finished[0]
