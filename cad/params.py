"""Load aether.yaml so every part is driven by one parameter file."""
from __future__ import annotations

from functools import lru_cache
from pathlib import Path
from types import SimpleNamespace

import yaml

ROOT = Path(__file__).resolve().parents[1]


def _ns(obj):
    if isinstance(obj, dict):
        return SimpleNamespace(**{k: _ns(v) for k, v in obj.items()})
    if isinstance(obj, list):
        return [_ns(v) for v in obj]
    return obj


@lru_cache(maxsize=1)
def load(path: Path | None = None) -> SimpleNamespace:
    data = yaml.safe_load((path or ROOT / "aether.yaml").read_text())
    return _ns(data)


P = load()
