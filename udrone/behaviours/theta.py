"""Bounded skill constants θ for CoRAL CEM (Table III). ROS-free.

Keys, first incumbent, bounds, blocks and env names come from
registry/skills.yaml (skill_registry.theta_space); this module only does the
arithmetic and the live theta.json file.
"""
from __future__ import annotations

import hashlib
import json
import os
import sys
from typing import Any, Dict, List, Optional, Sequence, Tuple

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import skill_registry as _reg  # noqa: E402

_SPACE = _reg.theta_space()

# Table III order — scaled search uses BOUNDS; NOW is the first incumbent (mu_0).
KEYS: Tuple[str, ...] = _SPACE["keys"]
NOW: Dict[str, float] = dict(_SPACE["now"])
# Intervals locked before gen 0 (scaled search lives in [0,1] over these).
BOUNDS: Dict[str, Tuple[float, float]] = dict(_SPACE["bounds"])
BLOCKS: Dict[str, Tuple[str, ...]] = dict(_SPACE["blocks"])
ENV_MAP: Dict[str, str] = dict(_SPACE["env"])

DEFAULT_PATH = os.environ.get(
    "UDRONE_THETA_FILE",
    "/root/udrone_boat/behaviours/theta.json",
)


def clamp(params: Dict[str, float]) -> Dict[str, float]:
    out = {}
    for k in KEYS:
        lo, hi = BOUNDS[k]
        v = float(params.get(k, NOW[k]))
        out[k] = max(lo, min(hi, v))
    return out


def merge(base: Optional[Dict[str, float]] = None, **updates: float) -> Dict[str, float]:
    p = dict(NOW if base is None else base)
    p.update({k: float(v) for k, v in updates.items() if k in KEYS})
    return clamp(p)


def scale_to_unit(params: Dict[str, float], keys: Sequence[str] = KEYS) -> List[float]:
    z = []
    for k in keys:
        lo, hi = BOUNDS[k]
        z.append((float(params[k]) - lo) / (hi - lo))
    return z


def unit_to_params(z: Sequence[float], keys: Sequence[str] = KEYS,
                   base: Optional[Dict[str, float]] = None) -> Dict[str, float]:
    p = dict(NOW if base is None else base)
    for k, u in zip(keys, z):
        lo, hi = BOUNDS[k]
        p[k] = lo + max(0.0, min(1.0, float(u))) * (hi - lo)
    return clamp(p)


def to_env(params: Dict[str, float]) -> Dict[str, str]:
    p = clamp(params)
    return {ENV_MAP[k]: f"{p[k]:.6g}" for k in KEYS}


def loads(obj: Any) -> Dict[str, float]:
    if isinstance(obj, str):
        obj = json.loads(obj)
    if not isinstance(obj, dict):
        raise ValueError("theta must be a JSON object")
    return clamp({k: float(obj.get(k, NOW[k])) for k in KEYS})


def load(path: Optional[str] = None) -> Dict[str, float]:
    path = path or DEFAULT_PATH
    if not path or not os.path.isfile(path):
        try:
            return clamp(_reg.load_incumbent()["theta"])
        except (OSError, _reg.RegistryError):
            return dict(NOW)
    with open(path, encoding="utf-8") as f:
        return loads(json.load(f))


def dump(params: Dict[str, float], path: Optional[str] = None) -> str:
    path = path or DEFAULT_PATH
    payload = clamp(params)
    os.makedirs(os.path.dirname(path) or ".", exist_ok=True)
    with open(path, "w", encoding="utf-8") as f:
        json.dump(payload, f, indent=2, sort_keys=True)
        f.write("\n")
    return path


def sha256(params: Optional[Dict[str, float]] = None, path: Optional[str] = None) -> str:
    if params is None:
        params = load(path)
    blob = json.dumps(clamp(params), sort_keys=True, separators=(",", ":")).encode()
    return hashlib.sha256(blob).hexdigest()


def block_keys(name: str) -> Tuple[str, ...]:
    if name not in BLOCKS:
        raise KeyError(f"unknown theta block {name!r}; choose {sorted(BLOCKS)}")
    return BLOCKS[name]
