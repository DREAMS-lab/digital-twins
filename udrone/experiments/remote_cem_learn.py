#!/usr/bin/env python3
"""Print a clear CEM gen-0 learning summary from the campaign artifacts."""
import json
from pathlib import Path

g = json.loads(Path("/root/log/coral_cem_full_g0_20261128/generation_00.json").read_text())
keys = g["keys"]
mu = g["mu"]
mu_n = g["mu_next"]
sig = g["sigma"]
sig_n = g["sigma_next"]

print("=== CEM gen 0 (rendezvous block, short) ===")
print(f"N={g['n']} rho={g['rho']} alpha={g['alpha']} elite={g['elite_ids']} ordered={g['ordered']}")
print()
print(f"{'key':<14} {'mu0':>8} {'mu1':>8} {'dmu':>8} {'sig0':>8} {'sig1':>8}")
for i, k in enumerate(keys):
    d = mu_n[k] - mu[k]
    print(f"{k:<14} {mu[k]:8.4f} {mu_n[k]:8.4f} {d:+8.4f} {sig[i]:8.4f} {sig_n[i]:8.4f}")

print()
print("=== candidates (rank order) ===")
by_id = {r["candidate"]: r for r in g["records"]}
for cid in g["ordered"]:
    r = by_id[cid]
    er = r["episode_results"][0]
    bp = r["block_params"]
    mark = "ELITE" if cid in g["elite_ids"] else "     "
    print(
        f"{mark} cand{cid}: mission_s={er['mission_s']:5.1f} latched={er['latched']} "
        f"chase={bp['chase_mps']:.3f} glide={bp['glide_mps']:.3f} "
        f"flare={bp['flare_mps']:.3f} capture={bp['capture_mps']:.3f} "
        f"aft={bp['aft_m']:.2f} kappa={bp['kappa']:.3f}"
    )

# Pilot baseline timing for context (nominal theta)
pilot = Path("/root/log/coral_pilot_full_20261128")
print()
print("=== pilot full-mission rdv wall times (nominal theta, for context) ===")
rdv_times = []
for ep in sorted(pilot.glob("episode_*")):
    sj = ep / "summary.json"
    if not sj.exists():
        continue
    s = json.loads(sj.read_text())
    for step in s.get("steps") or []:
        if step.get("type") == "rendezvous" and step.get("ok"):
            rdv_times.append((ep.name, step.get("wall_s")))
            print(f"  {ep.name}: rdv_wall_s={step.get('wall_s')}")
if rdv_times:
    vals = [t for _, t in rdv_times if t is not None]
    print(f"  n={len(vals)} mean={sum(vals)/len(vals):.1f}s  "
          f"min={min(vals):.1f}s max={max(vals):.1f}s")
