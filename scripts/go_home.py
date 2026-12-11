#!/usr/bin/env python
"""Drive the robot back to its start mark through the robot server (the same reset as between episodes), then
stop. The robot moves: only with the area clear and someone at the OpenCR switch.

    TB3_REMOTE_HOST=127.0.0.1 python scripts/go_home.py --env configs/env/real_course.yaml   # GPU box, via the tunnel
    python scripts/go_home.py --env configs/env/real_course.yaml --host 192.168.0.174        # laptop on the router
"""

import argparse
import math
import os
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from tb3_dreamer.env.home import go_home  # noqa: E402


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--env", default="configs/env/real.yaml", help="env config (its task.start.pose is home)")
    p.add_argument("--host", default=None, help="robot server host (default: TB3_REMOTE_HOST or the config)")
    p.add_argument("--port", type=int, default=None)
    a = p.parse_args()
    if a.host:
        os.environ["TB3_REMOTE_HOST"] = a.host
    if a.port:
        os.environ["TB3_REMOTE_PORT"] = str(a.port)
    x, y, yaw = go_home(a.env)
    print(f"home: robot at x {x:+.3f} m, y {y:+.3f} m, heading {math.degrees(yaw):+.1f} deg (start frame)")


if __name__ == "__main__":
    main()
