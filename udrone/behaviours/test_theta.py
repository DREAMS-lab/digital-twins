"""Offline checks for θ Table III helpers."""
from __future__ import annotations

import os
import tempfile

import theta as th

assert len(th.KEYS) == 15  # Table III (10) + hoop search extension (5)
assert set(th.NOW) == set(th.KEYS)
assert set(th.BOUNDS) == set(th.KEYS)
p = th.clamp({"chase_mps": 99.0, "kappa": -1.0})
assert p["chase_mps"] == th.BOUNDS["chase_mps"][1]
assert p["kappa"] == 0.0
z = th.scale_to_unit(th.NOW)
assert all(0.0 <= u <= 1.0 for u in z)
back = th.unit_to_params(z)
for k in th.KEYS:
    assert abs(back[k] - th.NOW[k]) < 1e-9
env = th.to_env(th.NOW)
assert env["UDRONE_RDV_KAPPA"] == "0"
assert "UDRONE_HOOP_SPEED" in env
with tempfile.TemporaryDirectory() as td:
    path = os.path.join(td, "theta.json")
    th.dump(th.NOW, path)
    loaded = th.load(path)
    assert loaded == th.clamp(th.NOW)
    assert len(th.sha256(loaded)) == 64
print("theta ok")
