"""The moonfall skill vocabulary: plain-language instruction -> one typed skill.

The vocabulary is ../registry/skills.yaml (MOONFALL_REGISTRY overrides the
directory). parse() is deterministic and needs no model: the operations agent
upstream turns free text into these phrases, and this module only accepts what
the registry names, with its defaults and flown bounds. No ROS, no Gazebo.
"""
import os
import re
from pathlib import Path

import yaml

REGISTRY = Path(os.environ.get("MOONFALL_REGISTRY", Path(__file__).resolve().parent.parent / "registry"))

NUMBER_RATE = re.compile(r"([+-]?\d+(?:\.\d+)?)\s*(?:deg(?:rees?)?\s*(?:/|per)\s*s(?:ec(?:ond)?)?|°\s*/\s*s|dps)\b")
RATE_KEY = re.compile(r"\bspin\s*(?:dps|rate)?\s*(?:of|=|:)?\s*([+-]?\d+(?:\.\d+)?)\b")
CCW = re.compile(r"\b(counter[- ]?clockwise|anti[- ]?clockwise|ccw)\b")
CW = re.compile(r"\b(clockwise|cw)\b")
TRUTH = re.compile(r"\b(truth|ground[- ]truth|gazebo pose|without (the )?(camera|vision)|no vision|blind)\b")
VISION = re.compile(r"\b(vision|camera|tags?|apriltags?)\b")
FROM_HOLD = re.compile(r"\b(from|at) the hold\b|\b(skip|without|no) (the |an )?approach\b|\bapproach\s*(off|false|0)\b")
WITH_APPROACH = re.compile(r"\bwith (the |an )?approach\b|\bapproach\s*(on|true|1)\b")


def load_skills(root=REGISTRY):
    doc = yaml.safe_load((Path(root) / "skills.yaml").read_text(encoding="utf-8")) or {}
    return doc.get("skills") or {}


def vocabulary(skills=None):
    """One line per skill for messages: name, what it does, its params."""
    skills = skills if skills is not None else load_skills()
    lines = []
    for name, spec in skills.items():
        params = spec.get("params") or {}
        p = ", ".join(f"{k} (default {v.get('default')})" for k, v in params.items())
        lines.append(f"{name}" + (f": {p}" if p else ""))
    return lines


def _mission_args(text, spec):
    params = spec.get("params") or {}
    rate_spec = params.get("spin_dps") or {}
    spin = float(rate_spec.get("default", 10.0))
    m = NUMBER_RATE.search(text) or RATE_KEY.search(text)
    explicit_sign = False
    if m:
        spin = float(m.group(1))
        explicit_sign = m.group(1)[0] in "+-"
    if not explicit_sign:
        if CCW.search(text):
            spin = abs(spin)
        elif CW.search(text):
            spin = -abs(spin)
    approach = bool((params.get("approach") or {}).get("default", True))
    if FROM_HOLD.search(text):
        approach = False
    elif WITH_APPROACH.search(text):
        approach = True
    guidance = (params.get("guidance") or {}).get("default", "vision")
    if TRUTH.search(text):
        guidance = "truth"
    elif VISION.search(text):
        guidance = "vision"
    lo, hi = rate_spec.get("bounds", [-15.0, 15.0])
    min_abs = float(rate_spec.get("min_abs", 0.0))
    if not lo <= spin <= hi or abs(spin) < min_abs:
        return None, (f"a station spin of {spin:+g} deg/s is outside the flown envelope "
                      f"({min_abs:g} to {hi:g} deg/s either way)")
    return {"spin_dps": spin, "guidance": guidance, "approach": approach}, None


def plan_for(skill, args):
    """The plan the panel shows: steps, then the panel's waypoints / path / end line."""
    if skill == "interstellar_mission":
        s, g, a = args["spin_dps"], args["guidance"], args.get("approach", True)
        sense = "counter-clockwise" if s > 0 else "clockwise"
        vision = g == "vision"
        if a:
            steps = ["reset the twin: station at the origin, moonfall 10 m behind it on the V-bar, unlatched (~40 s)",
                     f"station spins up to {s:+g} deg/s ({sense} about +Z)",
                     ("moonfall flies toward a coarse prior (1-2 m off) until the forward camera locks the "
                      "station's side tag 13, seen once per spin turn" if vision
                      else "moonfall approaches along the V-bar on Gazebo truth"),
                     "approach to 1.8 m out, advancing only while a sighting is fresh" if vision
                     else "approach to 1.8 m out",
                     "hand over to the up camera and slide in under the station to the hold, 1.5 m below the port",
                     "moonfall matches the station's spin (yaw and rate)",
                     f"close along the axis on {'the up camera (AprilTags 10-13)' if vision else 'Gazebo truth'}",
                     "latch inside 10 cm / 30 deg, hold docked 20 s"]
            return {"skill": skill, "args": args, "steps": steps, "waypoints": 3, "path_m": 11.5, "end": "docked"}
        steps = ["reset the twin: station at the origin, moonfall 1.5 m below it, unlatched (~40 s)",
                 f"station spins up to {s:+g} deg/s ({sense} about +Z)",
                 "moonfall arms and holds 1.5 m below the belly port on the docking axis",
                 "moonfall matches the station's spin (yaw and rate)",
                 f"close along the axis on {'the up camera (AprilTags 10/11/12)' if vision else 'Gazebo truth'}",
                 "latch inside 10 cm / 30 deg, hold docked 20 s"]
        return {"skill": skill, "args": args, "steps": steps, "waypoints": 1, "path_m": 1.33,
                "end": "docked"}
    if skill == "reset":
        return {"skill": skill, "args": {}, "steps": ["restart Gazebo and both PX4s (~40 s)"],
                "waypoints": 0, "path_m": 0, "end": "reset"}
    return {"skill": skill, "args": {}, "steps": ["stop the running mission; nozzles off"],
            "waypoints": 0, "path_m": 0, "end": "stopped"}


def parse(text, skills=None):
    """-> (plan, None) or (None, why). why is a needs-clarification message."""
    skills = skills if skills is not None else load_skills()
    t = " ".join(re.sub(r"^\s*moonfall\s*[:,]\s*", "", text.lower()).replace("_", " ").split())
    for name, spec in skills.items():
        if any(re.search(p, t) for p in spec.get("phrases") or []):
            if name == "interstellar_mission":
                args, why = _mission_args(t, spec)
                if why:
                    return None, why
                return plan_for(name, args), None
            return plan_for(name, {}), None
    return None, ("moonfall knows these skills: " + "; ".join(vocabulary(skills))
                  + '. For example "execute interstellar mission", "interstellar mission at -15 deg/s on truth", '
                  '"interstellar mission from the hold", "abort" or "reset".')
