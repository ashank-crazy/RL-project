"""Run directories: runs/<date>_<name>/ with the config and git hash saved alongside."""

from __future__ import annotations

import datetime as _dt
import json
import subprocess
from pathlib import Path

import yaml

from tb3_dreamer import ROOT


def git_hash() -> str:
    try:
        out = subprocess.run(
            ["git", "rev-parse", "--short", "HEAD"], cwd=ROOT, capture_output=True, text=True, check=True)
        dirty = subprocess.run(["git", "status", "--porcelain"], cwd=ROOT, capture_output=True, text=True).stdout
        return out.stdout.strip() + ("-dirty" if dirty.strip() else "")
    except Exception:
        return "unknown"


def make_logdir(name: str, base: str | Path = "runs") -> Path:
    stamp = _dt.datetime.now().strftime("%Y%m%d_%H%M%S")
    base = Path(base)
    if not base.is_absolute():
        base = ROOT / base
    logdir = base / f"{stamp}_{name}"
    logdir.mkdir(parents=True, exist_ok=False)
    return logdir


def save_run_meta(logdir: str | Path, config: dict, extra: dict | None = None) -> None:
    logdir = Path(logdir)
    logdir.mkdir(parents=True, exist_ok=True)
    with open(logdir / "config.yaml", "w") as f:
        yaml.safe_dump(config, f, sort_keys=False)
    meta = {"git_hash": git_hash(), "created": _dt.datetime.now().isoformat(timespec="seconds")}
    meta.update(extra or {})
    with open(logdir / "run.json", "w") as f:
        json.dump(meta, f, indent=2)
