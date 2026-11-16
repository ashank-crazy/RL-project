"""DayDreamer-style world-model RL for TurtleBot3 navigation.

Keep this module import-light: the robot server imports the package on the
system Python that ships with ROS 2, which has no RL dependencies installed.
"""

from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]

__all__ = ["ROOT"]
