"""Offline checks for registry/ (skills, missions, incumbent). ROS-free."""
from __future__ import annotations

import json
import os
import re
import shutil
import tempfile

import skill_registry as r
import theta as th

HERE = os.path.dirname(os.path.abspath(__file__))

reg = r.load_skills()

# Table III as printed in the paper; the registry must reproduce it exactly.
TABLE_III = {
    "chase_mps": (0.51, 0.25, 0.70), "glide_mps": (0.42, 0.20, 0.55),
    "flare_mps": (0.12, 0.06, 0.25), "capture_mps": (0.15, 0.08, 0.28),
    "aft_m": (6.0, 4.0, 8.0), "kappa": (0.0, 0.0, 1.0),
    "hoop_cruise_mps": (0.32, 0.16, 0.42), "gate_standoff_m": (1.20, 0.80, 2.00),
    "tag_thrust": (0.12, 0.05, 0.35), "turn_rate_rad_s": (0.30, 0.15, 0.50),
}
# Hoop search / pass-through extension; defaults are the run_hoop.py /
# hoop_geom.py constants they replaced.
HOOP_EXT = {
    "approach_standoff_m": (3.5, 2.0, 5.0), "search_mps": (0.32, 0.16, 0.50),
    "view_stand_m": (3.31, 2.4, 5.0), "punch_mps": (0.60, 0.35, 0.80),
    "lost_s": (1.5, 0.5, 3.0),
}
ts = r.theta_space(reg)
assert list(ts["keys"]) == list(TABLE_III) + list(HOOP_EXT), ts["keys"]
for k, (now, lo, hi) in {**TABLE_III, **HOOP_EXT}.items():
    assert ts["now"][k] == now and ts["bounds"][k] == (lo, hi), k
assert ts["blocks"] == {
    "rendezvous": ("chase_mps", "glide_mps", "flare_mps", "capture_mps", "aft_m", "kappa"),
    "hoop": ("hoop_cruise_mps", "gate_standoff_m") + tuple(HOOP_EXT),
    "approach": ("tag_thrust", "turn_rate_rad_s"),
}
import hoop_geom  # noqa: E402
assert ts["now"]["approach_standoff_m"] == hoop_geom.APPROACH_STANDOFF_M
assert ts["now"]["gate_standoff_m"] == hoop_geom.GATE_STANDOFF_M
assert ts["now"]["view_stand_m"] == hoop_geom.VIEW_STAND_M
# Every hoop theta env is forwarded by coral_behaviours (prefix UDRONE_HOOP_).
assert all(th.ENV_MAP[k].startswith("UDRONE_HOOP_") for k in ts["blocks"]["hoop"])
assert th.KEYS == ts["keys"] and th.ENV_MAP["kappa"] == "UDRONE_RDV_KAPPA"

# Precedence: command field > env > registry default; "" and None fall through.
assert r.param("approach_tag", "standoff_m", {}, env={}) == 1.5
assert r.param("approach_tag", "standoff_m", {}, env={"UDRONE_APPROACH_STANDOFF": "2.0"}) == "2.0"
assert r.param("approach_tag", "standoff_m", {"standoff_m": 0.9},
               env={"UDRONE_APPROACH_STANDOFF": "2.0"}) == 0.9
assert r.param("approach_tag", "standoff_m", {"standoff_m": None}, env={}) == 1.5
assert r.param("swim", "speed_mps", {}, env={"UDRONE_SWIM_SPEED": ""}) is None
assert r.param("goto", "timeout_s", env={}) == 120.0
assert r.param("survey", "timeout_s", env={}) == 180.0
assert r.skill_spec("approach") is r.skill_spec("approach_tag")
try:
    r.param("hoop", "no_such_param")
    raise AssertionError("unknown param accepted")
except r.RegistryError:
    pass

# coral_behaviours.py and run_hoop.py keep no literal copy of a registry default.
for fname in ("coral_behaviours.py", "run_hoop.py"):
    src = open(os.path.join(HERE, fname), encoding="utf-8").read()
    for name, spec in reg["skills"].items():
        for pname, p in (spec.get("params") or {}).items():
            env = p.get("env")
            if env and re.search(r'os\.environ\.get\(\s*"%s"\s*,' % re.escape(env), src):
                raise AssertionError(f"{fname} still hard-codes {env} ({name}.{pname})")
hoop_src = open(os.path.join(HERE, "run_hoop.py"), encoding="utf-8").read()
for k in ("approach_m=APPROACH_STANDOFF_M", "gate_m=GATE_STANDOFF_M", "stand=VIEW_STAND_M"):
    assert k in hoop_src, f"run_hoop.py no longer passes {k}"

# Mission spec.
m = r.load_mission("kiwanis_full")
assert m["sentence"] == (
    "otter_k drive a circle of 20 m diameter at 0.5 m/s and xudrone undock, "
    "approach tag, fly through the hoop, and rendezvous with otter_k")
assert [s["skill"] for s in r.mission_lane(m, "xudrone")] == [
    "dock", "approach_tag", "hoop", "rendezvous"]
assert [s["skill"] for s in r.mission_lane(m, "xudrone", "short")] == ["dock", "rendezvous"]
assert [s["skill"] for s in r.mission_lane(m, "xudrone", "hoop")] == ["dock", "hoop"]
assert m["cem"]["blocks"]["hoop"] == {"variant": "hoop", "ic": "circle_phase"}
assert abs(r.circle_phase_s(m, 0.25) - 31.4159) < 1e-3
assert m["lanes"]["otter_k"][0]["args"]["diameter_m"] == 20.0
for field, value in (("variant", "nope"), ("ic", "nope")):
    bad = json.loads(json.dumps(m))
    bad["cem"]["blocks"]["hoop"][field] = value
    try:
        r.validate_mission(bad, reg)
        raise AssertionError(f"unknown cem {field} accepted")
    except r.RegistryError:
        pass
bad = json.loads(json.dumps(m))
bad["lanes"]["xudrone"][2]["args"]["bogus"] = 1
try:
    r.validate_mission(bad, reg)
    raise AssertionError("unknown mission arg accepted")
except r.RegistryError:
    pass

# Incumbent: hashes agree with theta.py, repo theta.json is the incumbent.
inc = r.load_incumbent()
assert inc["theta_sha256"] == th.sha256(inc["theta"]) == r.theta_sha256(inc["theta"])
assert inc["theta_space_sha256"] == r.theta_space_sha256(reg)
repo_theta = os.path.join(HERE, "theta.json")
if os.path.isfile(repo_theta):
    assert th.load(repo_theta) == th.clamp(inc["theta"]), "theta.json drifted from the incumbent"

# Promotion round trip on a scratch copy.
with tempfile.TemporaryDirectory() as td:
    root = os.path.join(td, "registry")
    shutil.copytree(r.registry_dir(), root)
    chal = dict(inc["theta"], kappa=0.3)
    entry = r.promote(chal, {"wins": 16, "m": 20, "p_null": 0.006, "alpha": 0.05,
                             "path": "promotion.json"}, root=root, note="test")
    assert entry["version"] == inc["version"] + 1
    assert entry["parent"]["theta_sha256"] == inc["theta_sha256"]
    again = r.load_incumbent(root=root)
    assert again["theta"]["kappa"] == 0.3 and again["version"] == entry["version"]
    hist = os.path.join(root, "incumbent", "history", "kiwanis-lake_xudrone",
                        f"v{entry['version']:04d}.yaml")
    assert os.path.isfile(hist)
    hdir = os.path.join(root, "incumbent", "history", "kiwanis-lake_xudrone")
    os.remove(r._inc_path(root, r.WORLD, r.VEHICLE))
    shutil.copy(os.path.join(hdir, f"v{inc['version']:04d}.yaml"),
                r._inc_path(root, r.WORLD, r.VEHICLE))
    try:
        r.promote(chal, {}, root=root)
        raise AssertionError("history overwrite allowed")
    except r.RegistryError as ex:
        assert "append-only" in str(ex), ex
    live = os.path.join(td, "theta.json")
    r.install_incumbent(live, root=root)
    assert th.load(live) == th.clamp(inc["theta"])

# Space extension: from the Table III incumbent (v0000), old values stay and
# the new keys enter at their registry defaults.
with tempfile.TemporaryDirectory() as td:
    root = os.path.join(td, "registry")
    shutil.copytree(r.registry_dir(), root)
    hdir = os.path.join(root, "incumbent", "history", "kiwanis-lake_xudrone")
    for name in os.listdir(hdir):
        if name != "v0000.yaml":
            os.remove(os.path.join(hdir, name))
    shutil.copy(os.path.join(hdir, "v0000.yaml"), r._inc_path(root, r.WORLD, r.VEHICLE))
    entry = r.extend(root=root, note="test")
    assert entry["version"] == 1 and entry["extension"]["added"] == list(HOOP_EXT)
    assert entry["promoted_by"] is None
    for k, (now, _lo, _hi) in TABLE_III.items():
        assert entry["theta"][k] == now, k
    for k, (now, _lo, _hi) in HOOP_EXT.items():
        assert entry["theta"][k] == now, k
    assert r.load_incumbent(root=root)["theta_sha256"] == entry["theta_sha256"]
    try:
        r.extend(root=root)
        raise AssertionError("extend with nothing to add accepted")
    except r.RegistryError:
        pass
if inc.get("extension"):
    assert inc["version"] >= 1 and inc["extension"]["added"] == list(HOOP_EXT)

# Hoop ranking (experiments/episode_rank.py): pass beats miss, then sim time;
# paired ranks compare candidates on the same start only.
import sys  # noqa: E402
sys.path.insert(0, os.path.join(HERE, "..", "experiments"))
import episode_rank as er  # noqa: E402
ok_fast = {"variant": "hoop", "hoop_pass": True, "hoop_sim_s": 90.0,
           "steps": [{"type": "dock", "ok": True}, {"type": "hoop", "ok": True}]}
ok_slow = dict(ok_fast, hoop_sim_s=140.0)
miss_near = dict(ok_fast, hoop_pass=False, hoop_verdict={"real_miss_m": 0.5})
miss_far = dict(miss_near, hoop_verdict={"real_miss_m": 2.0})
no_detach = {"variant": "hoop", "steps": [{"type": "dock", "ok": False}]}
order = sorted([no_detach, miss_far, ok_slow, miss_near, ok_fast], key=er.key_for)
assert order == [ok_fast, ok_slow, miss_near, miss_far, no_detach]
# A pass that touched the ring ranks below every clean pass, however fast,
# and above any miss. A verdict without the field counts as untouched.
scrape_fast = dict(ok_fast, hoop_sim_s=40.0, hoop_verdict={"ring_touch_n": 2})
clean_slow = dict(ok_slow, hoop_verdict={"ring_touch_n": 0})
order = sorted([miss_near, scrape_fast, clean_slow, ok_fast], key=er.key_for)
assert order == [ok_fast, clean_slow, scrape_fast, miss_near]
# The punch-entry parameters are registered, and not part of theta.
for name, want in (("punch_vlat_mps", 0.08), ("punch_yaw_deg", 15.0),
                   ("punch_lead_m", 0.60), ("punch_abort_m", 0.26)):
    assert r.param("hoop", name, env={}) == want, name
    assert name not in r.theta_space()["keys"], name
# Candidate 0 is slow on an easy start, candidate 1 fast on it but misses a hard one.
assert er.paired_mean_rank([[ok_slow, ok_slow], [ok_fast, miss_near]]) == [1.5, 1.5]
assert er.paired_mean_rank([[ok_fast, ok_slow], [ok_slow, miss_far]]) == [1.0, 2.0]

prov = r.provenance(m)
assert {"skills_sha256", "theta_space_sha256", "mission_sha256", "incumbent_version"} <= set(prov)
print("skill_registry ok")
