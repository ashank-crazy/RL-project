#!/usr/bin/env python
"""Train DreamerV3 on TurtleBot3 navigation.

    python scripts/train_dreamer.py --configs tb3 tb3_mock cpu debug --logdir runs/{timestamp}_dreamer_dbg
    python scripts/train_dreamer.py --configs tb3 tb3_mock --logdir runs/{timestamp}_dreamer_mock
    python scripts/train_dreamer.py --configs tb3 tb3_gazebo --logdir runs/{timestamp}_dreamer_gazebo
    python scripts/train_dreamer.py --configs tb3 tb3_real --logdir runs/{timestamp}_dreamer_real

Config blocks live in configs/dreamer.yaml; any key can be overridden as a flag.
"""

import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from tb3_dreamer.dreamer.train import main  # noqa: E402

if __name__ == "__main__":
    main()
