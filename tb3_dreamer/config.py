"""YAML config loading with dotted overrides. Used by both the RL side and the robot server."""

from __future__ import annotations

import copy
from pathlib import Path
from typing import Any, Iterable, Mapping

import yaml

from tb3_dreamer import ROOT


def resolve_path(path: str | Path) -> Path:
    """Relative paths are resolved against the repo root, so configs work from any cwd."""
    p = Path(path).expanduser()
    if not p.is_absolute() and not p.exists():
        candidate = ROOT / p
        if candidate.exists():
            return candidate
    return p


def load_yaml(path: str | Path) -> dict:
    with open(resolve_path(path), "r") as f:
        data = yaml.safe_load(f)
    return data or {}


def set_dotted(cfg: dict, key: str, value: Any) -> None:
    """set_dotted(cfg, 'task.reward.goal', 5.0) -> cfg['task']['reward']['goal'] = 5.0"""
    parts = key.split(".")
    node = cfg
    for part in parts[:-1]:
        if part not in node or not isinstance(node[part], dict):
            node[part] = {}
        node = node[part]
    node[parts[-1]] = value


def deep_update(base: dict, updates: Mapping) -> dict:
    for key, value in updates.items():
        if "." in key:
            set_dotted(base, key, value)
        elif isinstance(value, Mapping) and isinstance(base.get(key), dict):
            deep_update(base[key], value)
        else:
            base[key] = copy.deepcopy(value)
    return base


def parse_override(item: str) -> tuple[str, Any]:
    """'task.max_steps=500' -> ('task.max_steps', 500); values are parsed as YAML."""
    if "=" not in item:
        raise ValueError(f"override must look like key=value, got {item!r}")
    key, raw = item.split("=", 1)
    return key.strip(), yaml.safe_load(raw)


def load_config(
    source: str | Path | Mapping,
    overrides: Mapping | Iterable[str] | None = None,
) -> dict:
    """Load a YAML file (or copy a dict) and apply overrides.

    `overrides` is either a mapping (nested or dotted keys) or an iterable of
    'a.b.c=value' strings as typed on a command line.

    A file may start from others with a top-level `base: configs/env/gazebo.yaml` (or a list of files): the
    bases are loaded first (recursively, merged in order) and this file's keys are merged on top (nested dicts
    merge, lists replace).
    """
    if isinstance(source, Mapping):
        cfg = copy.deepcopy(dict(source))
    else:
        cfg = load_yaml(source)
        bases = cfg.pop("base", None)
        if bases:
            merged: dict = {}
            for b in [bases] if isinstance(bases, (str, Path)) else bases:
                parent = load_config(b)
                parent.pop("_source", None)
                deep_update(merged, parent)
            cfg = deep_update(merged, cfg)
        cfg.setdefault("_source", str(resolve_path(source)))
    if overrides:
        if isinstance(overrides, Mapping):
            deep_update(cfg, overrides)
        else:
            deep_update(cfg, dict(parse_override(o) for o in overrides))
    return cfg
