"""Backend interface: what the task needs from a robot (mock, Gazebo or real)."""

from __future__ import annotations

import abc

from tb3_dreamer.env.core import RawObs


class RobotBridge(abc.ABC):
    """Commands a robot and reads its sensors. One instance = one robot."""

    # True if reset() takes `via`: waypoints for a robot that drives back to the start (the robot server)
    accepts_via = False

    @abc.abstractmethod
    def reset(self, start_pose, goal_xy) -> RawObs:
        """Put the robot at `start_pose` (x, y, yaw) and mark `goal_xy`, then observe.

        A real robot drives itself back; a simulator teleports. Either may ignore
        the arguments it cannot honour.
        """

    @abc.abstractmethod
    def step(self, v: float, w: float) -> RawObs:
        """Apply (v, w) for one control period, then observe."""

    @abc.abstractmethod
    def stop(self) -> None:
        """Zero the velocity command immediately."""

    def seed(self, seed: int | None) -> None:
        """Reseed any randomness the backend owns (sensor noise in the mock)."""

    def is_free(self, x: float, y: float) -> bool:
        """Whether (x, y) is a valid goal position. Backends with a map override this."""
        return True

    def render(self, goal_xy=None):
        """Optional top-down RGB uint8 image for videos."""
        return None

    def close(self) -> None:
        pass


def make_bridge(cfg: dict, seed: int | None = None) -> RobotBridge:
    backend = cfg.get("backend", "mock")
    if backend == "mock":
        from tb3_dreamer.env.mock import MockBridge
        return MockBridge(cfg, seed=seed)
    if backend == "remote":
        from tb3_dreamer.env.remote import RemoteBridge
        return RemoteBridge(cfg)
    raise ValueError(f"unknown backend {backend!r}; expected 'mock' or 'remote'")
