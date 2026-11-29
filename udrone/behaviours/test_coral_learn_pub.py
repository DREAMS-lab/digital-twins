"""Layout packing for /coral/learn topics — no live ROS graph required."""
from __future__ import annotations

import math
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import coral_learn_pub as cl

assert cl.THETA_DIM == 10
assert len(cl.THETA_NAMES) == 10
assert cl.THETA_NAMES[0] == "chase" and cl.THETA_NAMES[-1] == "turn_rate"
assert cl.PHASE_NAMES[cl.PHASE_PROMOTE] == "promote"
assert cl.PHASE_NAMES[cl.PHASE_ANCHOR] == "anchor"

# pad_theta: truncate, pad, NaN/inf -> 0
assert cl.pad_theta([1.0, 2.0]) == [1.0, 2.0] + [0.0] * 8
assert cl.pad_theta(list(range(20))) == [float(i) for i in range(10)]
assert cl.pad_theta([float("nan"), float("inf"), -1.0])[0:3] == [0.0, 0.0, -1.0]

# active sigma stats over rendezvous block only
sig = [0.2, 0.4, 0.6, 0.8, 1.0, 1.2, 9.0, 9.0, 9.0, 9.0]
mean, mx = cl.active_sigma_stats(sig, list(range(6)))
assert abs(mean - 0.7) < 1e-9 and abs(mx - 1.2) < 1e-9

state = cl.LearnState(
    generation=2,
    episode=17,
    candidate=3,
    phase=cl.PHASE_FLY,
    valid_rate=1.5,  # clamp
    incumbent_complete=-0.1,
    promo_wins=4,
    promo_blocks=6,
    promotions=1,
    mu=[0.1, 0.2],
    sigma=sig,
    block="rendezvous",
    active_dims=list(range(6)),
    plan_hash="p",
    theta_hash="t",
    manifest_hash="m",
    note="unit",
)
n = state.normalized()
assert n.valid_rate == 1.0 and n.incumbent_complete == 0.0
assert len(n.mu) == 10 and n.mu[0] == 0.1 and n.mu[2] == 0.0
assert abs(n.sigma_mean - 0.7) < 1e-9 and abs(n.sigma_max - 1.2) < 1e-9
assert int(n.phase) == cl.PHASE_FLY

# Bad phase falls back to idle
assert int(cl.LearnState(phase=99).normalized().phase) == cl.PHASE_IDLE

status = cl.pack_status(state)
required = {
    "generation", "episode", "candidate", "phase", "phase_name",
    "sigma_mean", "sigma_max", "valid_rate", "incumbent_complete",
    "promo_wins", "promo_blocks", "promotions", "episodes_since_promo",
    "mu", "sigma", "theta_names", "block", "active_dims",
    "plan_hash", "theta_hash", "manifest_hash", "note",
}
assert required <= set(status.keys()), set(status.keys())
assert status["phase_name"] == "fly"
assert status["block"] == "rendezvous"
assert status["theta_names"] == list(cl.THETA_NAMES)
assert len(status["mu"]) == 10 and len(status["sigma"]) == 10

scalars = cl.pack_scalars(state)
assert set(scalars.keys()) == {name for name, _ in cl.SCALAR_TOPICS}
assert scalars["generation"] == 2.0
assert scalars["phase"] == float(cl.PHASE_FLY)
assert abs(scalars["sigma_mean"] - 0.7) < 1e-9

mu, sigma = cl.pack_mu_sigma(state)
assert len(mu) == 10 and len(sigma) == 10
assert sigma[6] == 9.0  # inactive dims still carried in the array

# Explicit sigma_mean when no sigma vector and no active dims
bare = cl.LearnState(sigma_mean=0.33, sigma_max=0.5).normalized()
assert abs(bare.sigma_mean - 0.33) < 1e-9 and abs(bare.sigma_max - 0.5) < 1e-9

# Topic name constants match the plan
assert cl.STATUS_TOPIC == "/coral/learn/status"
assert cl.MU_TOPIC == "/coral/learn/mu"
assert cl.SIGMA_TOPIC == "/coral/learn/sigma"
for name, _ in cl.SCALAR_TOPICS:
    assert name  # non-empty; full path is TOPIC_PREFIX/name

print("coral_learn_pub ok")
