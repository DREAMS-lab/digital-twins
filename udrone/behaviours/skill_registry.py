#!/usr/bin/env python3
"""CoRAL skill / mission / incumbent registry (udrone/registry). ROS-free.

  registry/skills.yaml                 skills, params, defaults, theta bounds
  registry/missions/<id>.yaml          mission specs (lanes, variants, CEM, promotion)
  registry/incumbent/<world>_<vehicle>.yaml          live incumbent theta
  registry/incumbent/history/<world>_<vehicle>/vNNNN.yaml   every version, append-only

CLI:
  skill_registry.py check                 validate everything, print hashes
  skill_registry.py show [skill]          defaults (and env names) per skill
  skill_registry.py install               write the incumbent to UDRONE_THETA_FILE
  skill_registry.py promote --theta F --report R [--note TEXT]
  skill_registry.py extend [--note TEXT]  new version after theta_order gained keys
"""
from __future__ import annotations

import argparse
import datetime as _dt
import hashlib
import json
import os
import sys
from typing import Any, Dict, List, Mapping, Optional, Tuple

import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
WORLD = "kiwanis-lake"
VEHICLE = "xudrone"


def registry_dir() -> str:
    env = os.environ.get("UDRONE_REGISTRY")
    if env:
        return env
    return os.path.normpath(os.path.join(HERE, "..", "registry"))


def _read_yaml(path: str) -> Any:
    with open(path, encoding="utf-8") as f:
        return yaml.safe_load(f)


def _sha(obj: Any) -> str:
    blob = json.dumps(obj, sort_keys=True, separators=(",", ":")).encode()
    return hashlib.sha256(blob).hexdigest()


class RegistryError(ValueError):
    pass


# ------------------------------------------------------------------ skills
_CACHE: Dict[str, Tuple[float, Dict[str, Any]]] = {}


def load_skills(root: Optional[str] = None) -> Dict[str, Any]:
    path = os.path.join(root or registry_dir(), "skills.yaml")
    mtime = os.path.getmtime(path)
    hit = _CACHE.get(path)
    if hit and hit[0] == mtime:
        return hit[1]
    reg = _read_yaml(path)
    validate_skills(reg)
    _CACHE[path] = (mtime, reg)
    return reg


def validate_skills(reg: Mapping[str, Any]) -> None:
    skills = reg.get("skills")
    if not isinstance(skills, dict) or not skills:
        raise RegistryError("skills.yaml: no skills")
    seen_alias = {}
    for name, spec in skills.items():
        if not isinstance(spec, dict):
            raise RegistryError(f"skill {name}: not a mapping")
        for alias in [name] + list(spec.get("aliases") or []):
            if alias in seen_alias:
                raise RegistryError(f"command type {alias!r} on {seen_alias[alias]} and {name}")
            seen_alias[alias] = name
        params = spec.get("params") or {}
        for pname, p in params.items():
            if not isinstance(p, dict) or "default" not in p:
                raise RegistryError(f"{name}.{pname}: needs a default (null allowed)")
            th = p.get("theta")
            if th is not None:
                lo, hi = th.get("bounds") or (None, None)
                if lo is None or hi is None or not lo < hi:
                    raise RegistryError(f"{name}.{pname}: theta bounds must be [lo, hi], lo < hi")
                if not lo <= float(p["default"]) <= hi:
                    raise RegistryError(f"{name}.{pname}: default outside theta bounds")
                if not p.get("env"):
                    raise RegistryError(f"{name}.{pname}: theta param needs an env name")
        dup = set(params) & set(spec.get("fields") or [])
        if dup:
            raise RegistryError(f"skill {name}: {sorted(dup)} in both params and fields")
    found = {k for k, _ in _theta_params(reg)}
    order = list(reg.get("theta_order") or [])
    if sorted(order) != sorted(found) or len(order) != len(set(order)):
        raise RegistryError(
            f"theta_order {order} does not match theta params {sorted(found)}")


def _theta_params(reg: Mapping[str, Any]):
    for sname, spec in reg["skills"].items():
        for pname, p in (spec.get("params") or {}).items():
            if p.get("theta") is not None:
                yield pname, dict(p, skill=sname)


def skill_spec(skill: str, reg: Optional[Mapping[str, Any]] = None) -> Dict[str, Any]:
    reg = reg or load_skills()
    skills = reg["skills"]
    if skill in skills:
        return skills[skill]
    for name, spec in skills.items():
        if skill in (spec.get("aliases") or []):
            return spec
    raise RegistryError(f"unknown skill {skill!r}")


def default(skill: str, name: str, reg: Optional[Mapping[str, Any]] = None) -> Any:
    params = skill_spec(skill, reg).get("params") or {}
    if name not in params:
        raise RegistryError(f"{skill}.{name} is not in skills.yaml")
    return params[name]["default"]


def param(skill: str, name: str, cmd: Optional[Mapping[str, Any]] = None,
          env: Optional[Mapping[str, str]] = None,
          reg: Optional[Mapping[str, Any]] = None) -> Any:
    """Command field > environment variable > registry default (may be None)."""
    params = skill_spec(skill, reg).get("params") or {}
    if name not in params:
        raise RegistryError(f"{skill}.{name} is not in skills.yaml")
    if cmd is not None and cmd.get(name) not in (None, ""):
        return cmd[name]
    env_name = params[name].get("env")
    env = os.environ if env is None else env
    if env_name and env.get(env_name) not in (None, ""):
        return env[env_name]
    return params[name]["default"]


def theta_space(reg: Optional[Mapping[str, Any]] = None) -> Dict[str, Any]:
    """Keys (Table III order), first incumbent, bounds, blocks, env names."""
    reg = reg or load_skills()
    by_key = dict(_theta_params(reg))
    keys = tuple(reg["theta_order"])
    blocks: Dict[str, List[str]] = {}
    for k in keys:
        blocks.setdefault(by_key[k]["theta"]["block"], []).append(k)
    return {
        "keys": keys,
        "now": {k: float(by_key[k]["default"]) for k in keys},
        "bounds": {k: tuple(float(b) for b in by_key[k]["theta"]["bounds"]) for k in keys},
        "blocks": {b: tuple(v) for b, v in blocks.items()},
        "env": {k: by_key[k]["env"] for k in keys},
        "skill": {k: by_key[k]["skill"] for k in keys},
    }


def theta_space_sha256(reg: Optional[Mapping[str, Any]] = None) -> str:
    ts = theta_space(reg)
    return _sha({"keys": list(ts["keys"]), "bounds": {k: list(v) for k, v in ts["bounds"].items()},
                 "blocks": {k: list(v) for k, v in ts["blocks"].items()}})


def skills_sha256(reg: Optional[Mapping[str, Any]] = None) -> str:
    return _sha(reg or load_skills())


def language_map(reg: Optional[Mapping[str, Any]] = None) -> Dict[str, List[str]]:
    """Language action -> registry skills it may compile to."""
    out: Dict[str, List[str]] = {}
    for name, spec in (reg or load_skills())["skills"].items():
        for action in spec.get("language") or []:
            out.setdefault(action, []).append(name)
    return out


def accepted_fields(skill: str, reg: Optional[Mapping[str, Any]] = None) -> set:
    spec = skill_spec(skill, reg)
    return set(spec.get("params") or {}) | set(spec.get("fields") or [])


# ---------------------------------------------------------------- missions
def load_mission(mission_id: str = "kiwanis_full", root: Optional[str] = None) -> Dict[str, Any]:
    root = root or registry_dir()
    m = _read_yaml(os.path.join(root, "missions", f"{mission_id}.yaml"))
    validate_mission(m, load_skills(root))
    return m


def validate_mission(m: Mapping[str, Any], reg: Mapping[str, Any]) -> None:
    lanes = m.get("lanes") or {}
    if not lanes:
        raise RegistryError(f"mission {m.get('id')}: no lanes")
    for vehicle, steps in lanes.items():
        for step in steps:
            spec = skill_spec(step["skill"], reg)
            if spec.get("vehicle") not in (vehicle, "any"):
                raise RegistryError(
                    f"mission {m['id']}: {step['skill']} runs on {spec.get('vehicle')}, not {vehicle}")
            bad = set(step.get("args") or {}) - accepted_fields(step["skill"], reg)
            if bad:
                raise RegistryError(f"mission {m['id']}: {step['skill']} has unknown args {sorted(bad)}")
    for name, var in (m.get("variants") or {}).items():
        for vehicle, picks in var.items():
            have = [s["skill"] for s in lanes.get(vehicle, [])]
            missing = [p for p in picks if p not in have]
            if missing:
                raise RegistryError(f"variant {name}: {missing} not in the {vehicle} lane")
    for block, spec in ((m.get("cem") or {}).get("blocks") or {}).items():
        if block not in theta_space(reg)["blocks"]:
            raise RegistryError(f"mission {m['id']}: cem block {block!r} has no theta params")
        variant = (spec or {}).get("variant")
        if variant not in (None, "full") and variant not in (m.get("variants") or {}):
            raise RegistryError(f"mission {m['id']}: cem block {block} uses unknown variant {variant!r}")
        ic = (spec or {}).get("ic")
        if ic is not None and ic not in (m.get("ic") or {}):
            raise RegistryError(f"mission {m['id']}: cem block {block} uses unknown ic {ic!r}")


def mission_lane(m: Mapping[str, Any], vehicle: str, variant: Optional[str] = None) -> List[Dict[str, Any]]:
    steps = list(m["lanes"][vehicle])
    if variant:
        picks = (m.get("variants") or {}).get(variant, {}).get(vehicle)
        if picks is None:
            raise RegistryError(f"mission {m['id']} has no variant {variant!r} for {vehicle}")
        steps = [s for s in steps if s["skill"] in picks]
    return steps


def circle_phase_s(m: Mapping[str, Any], lap_frac: float) -> float:
    """Seconds of boat circling that cover lap_frac of the mission circle."""
    import math
    a = m["lanes"]["otter_k"][0]["args"]
    return float(lap_frac) * math.pi * float(a["diameter_m"]) / float(a["speed_mps"])


def mission_sha256(m: Mapping[str, Any]) -> str:
    return _sha(m)


# --------------------------------------------------------------- incumbent
def _inc_path(root: str, world: str, vehicle: str) -> str:
    return os.path.join(root, "incumbent", f"{world}_{vehicle}.yaml")


def _hist_dir(root: str, world: str, vehicle: str) -> str:
    return os.path.join(root, "incumbent", "history", f"{world}_{vehicle}")


def load_incumbent(world: str = WORLD, vehicle: str = VEHICLE,
                   root: Optional[str] = None) -> Dict[str, Any]:
    root = root or registry_dir()
    inc = _read_yaml(_inc_path(root, world, vehicle))
    ts = theta_space(load_skills(root))
    theta = inc.get("theta") or {}
    if set(theta) != set(ts["keys"]):
        raise RegistryError(f"incumbent keys {sorted(theta)} != theta_order")
    for k, v in theta.items():
        lo, hi = ts["bounds"][k]
        if not lo <= float(v) <= hi:
            raise RegistryError(f"incumbent {k}={v} outside [{lo}, {hi}]")
    return inc


def theta_sha256(theta: Mapping[str, float]) -> str:
    """Same digest as theta.sha256 (clamped, sorted, compact JSON)."""
    return _sha({k: float(v) for k, v in theta.items()})


def _dump_yaml(path: str, obj: Mapping[str, Any], header: str) -> None:
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path, "w", encoding="utf-8") as f:
        f.write(header)
        yaml.safe_dump(dict(obj), f, sort_keys=False, default_flow_style=False)


_INC_HEADER = (
    "# Live incumbent theta. Changes only by a promotion (skill_registry.py promote,\n"
    "# called by promote_paired.py --install-on-promote), each recorded under history/.\n"
    "# Edit by hand only with a matching history entry.\n"
)


def promote(theta: Mapping[str, float], report: Mapping[str, Any],
            world: str = WORLD, vehicle: str = VEHICLE,
            root: Optional[str] = None, note: str = "") -> Dict[str, Any]:
    root = root or registry_dir()
    old = load_incumbent(world, vehicle, root)
    ts = theta_space(load_skills(root))
    new_theta = {k: round(float(theta[k]), 6) for k in ts["keys"]}
    entry = {
        "world": world,
        "vehicle": vehicle,
        "version": int(old["version"]) + 1,
        "date": _dt.date.today().isoformat(),
        "parent": {"version": old["version"], "theta_sha256": old["theta_sha256"]},
        "theta_space_sha256": theta_space_sha256(load_skills(root)),
        "theta_sha256": theta_sha256(new_theta),
        "promoted_by": {
            "report": report.get("path"),
            "wins": report.get("wins"),
            "m": report.get("m"),
            "p_null": report.get("p_null"),
            "alpha": report.get("alpha"),
        },
        "note": note,
        "theta": new_theta,
    }
    hist = os.path.join(_hist_dir(root, world, vehicle), f"v{entry['version']:04d}.yaml")
    if os.path.exists(hist):
        raise RegistryError(f"{hist} exists; history is append-only")
    _dump_yaml(hist, entry, "# Promotion record (append-only).\n")
    _dump_yaml(_inc_path(root, world, vehicle), entry, _INC_HEADER)
    return entry


def extend(world: str = WORLD, vehicle: str = VEHICLE, root: Optional[str] = None,
           note: str = "") -> Dict[str, Any]:
    """New version after theta_order grew: old values kept, new keys at their defaults."""
    root = root or registry_dir()
    old = _read_yaml(_inc_path(root, world, vehicle))
    reg = load_skills(root)
    ts = theta_space(reg)
    have = old.get("theta") or {}
    dropped = sorted(set(have) - set(ts["keys"]))
    if dropped:
        raise RegistryError(f"theta keys {dropped} were removed; extend only adds keys")
    added = [k for k in ts["keys"] if k not in have]
    if not added:
        raise RegistryError("incumbent already has every theta key")
    new_theta = {k: round(float(have[k] if k in have else ts["now"][k]), 6) for k in ts["keys"]}
    entry = {
        "world": world,
        "vehicle": vehicle,
        "version": int(old["version"]) + 1,
        "date": _dt.date.today().isoformat(),
        "parent": {"version": old["version"], "theta_sha256": old["theta_sha256"]},
        "theta_space_sha256": theta_space_sha256(reg),
        "theta_sha256": theta_sha256(new_theta),
        "promoted_by": None,
        "extension": {"added": added, "parent_theta_space_sha256": old.get("theta_space_sha256")},
        "note": note,
        "theta": new_theta,
    }
    hist = os.path.join(_hist_dir(root, world, vehicle), f"v{entry['version']:04d}.yaml")
    if os.path.exists(hist):
        raise RegistryError(f"{hist} exists; history is append-only")
    _dump_yaml(hist, entry, "# Theta space extension (append-only); not a promotion.\n")
    _dump_yaml(_inc_path(root, world, vehicle), entry, _INC_HEADER)
    return entry


def install_incumbent(path: Optional[str] = None, world: str = WORLD,
                      vehicle: str = VEHICLE, root: Optional[str] = None) -> str:
    """Write the incumbent to the live theta file the skills read."""
    import theta as th
    inc = load_incumbent(world, vehicle, root)
    return th.dump(inc["theta"], path)


def provenance(mission: Optional[Mapping[str, Any]] = None,
               root: Optional[str] = None) -> Dict[str, Any]:
    """Hashes stored with every episode / generation / promotion record."""
    reg = load_skills(root)
    out = {
        "skills_sha256": skills_sha256(reg),
        "theta_space_sha256": theta_space_sha256(reg),
    }
    try:
        inc = load_incumbent(root=root)
        out["incumbent_version"] = inc["version"]
        out["incumbent_theta_sha256"] = inc["theta_sha256"]
    except (OSError, RegistryError):
        pass
    if mission is not None:
        out["mission_id"] = mission.get("id")
        out["mission_sha256"] = mission_sha256(mission)
    return out


# --------------------------------------------------------------------- CLI
def _cmd_check(_args) -> int:
    reg = load_skills()
    m = load_mission()
    inc = load_incumbent()
    if inc["theta_space_sha256"] != theta_space_sha256(reg):
        print("WARN incumbent was recorded under different theta bounds", file=sys.stderr)
    if theta_sha256(inc["theta"]) != inc["theta_sha256"]:
        raise RegistryError("incumbent theta_sha256 does not match its theta")
    print(json.dumps({
        "registry": registry_dir(),
        "skills": len(reg["skills"]),
        "theta_keys": list(theta_space(reg)["keys"]),
        **provenance(m),
    }, indent=2))
    return 0


def _cmd_show(args) -> int:
    reg = load_skills()
    names = [args.skill] if args.skill else list(reg["skills"])
    for name in names:
        spec = skill_spec(name, reg)
        print(f"{name} ({spec.get('vehicle')})")
        for pname, p in (spec.get("params") or {}).items():
            extra = f"  env={p['env']}" if p.get("env") else ""
            if p.get("theta"):
                extra += f"  theta[{p['theta']['block']}] {p['theta']['bounds']}"
            print(f"  {pname} = {p['default']!r}{extra}")
    return 0


def _cmd_install(args) -> int:
    print(install_incumbent(args.path or None))
    return 0


def _cmd_promote(args) -> int:
    import theta as th
    with open(args.report, encoding="utf-8") as f:
        report = json.load(f)
    if not report.get("promote"):
        raise RegistryError(f"{args.report} does not say promote")
    report.setdefault("path", os.path.abspath(args.report))
    entry = promote(th.load(args.theta), report, note=args.note)
    install_incumbent()
    print(json.dumps({"version": entry["version"], "theta_sha256": entry["theta_sha256"]}))
    print("REGISTRY_CHANGED copy registry/incumbent back to the digital-twins repo", file=sys.stderr)
    return 0


def _cmd_extend(args) -> int:
    entry = extend(note=args.note)
    install_incumbent()
    print(json.dumps({"version": entry["version"], "added": entry["extension"]["added"],
                      "theta_sha256": entry["theta_sha256"]}))
    print("REGISTRY_CHANGED copy registry/incumbent back to the digital-twins repo", file=sys.stderr)
    return 0


def main(argv=None) -> int:
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = p.add_subparsers(dest="cmd", required=True)
    sub.add_parser("check").set_defaults(fn=_cmd_check)
    s = sub.add_parser("show")
    s.add_argument("skill", nargs="?")
    s.set_defaults(fn=_cmd_show)
    s = sub.add_parser("install")
    s.add_argument("--path", default="")
    s.set_defaults(fn=_cmd_install)
    s = sub.add_parser("promote")
    s.add_argument("--theta", required=True)
    s.add_argument("--report", required=True)
    s.add_argument("--note", default="")
    s.set_defaults(fn=_cmd_promote)
    s = sub.add_parser("extend")
    s.add_argument("--note", default="")
    s.set_defaults(fn=_cmd_extend)
    args = p.parse_args(argv)
    return args.fn(args)


if __name__ == "__main__":
    sys.exit(main())
