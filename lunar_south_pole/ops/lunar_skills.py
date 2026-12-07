"""The southpole skill vocabulary: plain-language instruction -> one typed skill.

The vocabulary is ../registry/skills.yaml (LUNAR_REGISTRY overrides the
directory). parse() is deterministic and needs no model: the operations agent
upstream turns free text into these phrases, and this module only accepts what
the registry names, with its defaults and flown bounds. No ROS, no Gazebo.
"""
import math
import os
import re
from pathlib import Path

import yaml

REGISTRY = Path(os.environ.get("LUNAR_REGISTRY", Path(__file__).resolve().parent.parent / "registry"))

NUM = r"(\d+(?:\.\d+)?)"
ALT = [re.compile(NUM + r"\s*m(?:et(?:er|re)s?)?\s+(?:high|up|altitude|above)\b"),
       re.compile(r"\b(?:at|altitude|height|alt)\s*(?:of|=|:)?\s*" + NUM
                  + r"\s*m(?:et(?:er|re)s?)?\b(?!\s+(?:radius|ring|out|from|round|around))"),
       re.compile(r"\balt(?:itude)?(?: m)?\s*(?:=|:)?\s*" + NUM + r"\b")]
RADIUS = [re.compile(NUM + r"\s*m(?:et(?:er|re)s?)?\s+(?:radius|ring|out|from the base|round|around)\b"),
          re.compile(r"\bradius(?: m)?\s*(?:of|=|:)?\s*" + NUM + r"\b")]
POINTS = [re.compile(r"\bpoints\s*(?:=|:)?\s*(\d+)\b"),
          re.compile(r"\b(\d+)\s*(?:-\s*)?(?:points?|waypoints?|wps?)\b")]
NO_RESET = re.compile(r"\b(from here|where (it|they) (is|are)|no reset|without (a |the )?reset|"
                      r"skip the reset|don'?t reset|reset\s*(false|off|0))\b")
WITH_RESET = re.compile(r"\breset\s*(true|on|1)\b")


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


def _first(patterns, text):
    for p in patterns:
        m = p.search(text)
        if m:
            return m.group(1)
    return None


def _mission_args(text, spec):
    params = spec.get("params") or {}
    out = {}
    for key, patterns, cast in (("alt_m", ALT, float), ("radius_m", RADIUS, float), ("points", POINTS, int)):
        p = params.get(key) or {}
        v = _first(patterns, text)
        v = cast(float(v)) if v is not None else cast(p.get("default"))
        lo, hi = p.get("bounds", [v, v])
        if not lo <= v <= hi:
            return None, (f"{key} {v:g} is outside the flown envelope ({lo:g} to {hi:g}"
                          f"{' ' + p['unit'] if p.get('unit') else ''})")
        out[key] = v
    reset = bool((params.get("reset") or {}).get("default", True))
    if NO_RESET.search(text):
        reset = False
    elif WITH_RESET.search(text):
        reset = True
    out["reset"] = reset
    return out, None


def plan_for(skill, args):
    """The plan the panel shows: steps, then the panel's waypoints / path / end line."""
    if skill == "moonbase_mission":
        a, r, n = args["alt_m"], args["radius_m"], args["points"]
        steps = (["reset the twin: rover at the landing site, moonfall latched on its pad, Gazebo GUI and HUD up (~60 s)"]
                 if args["reset"] else [])
        steps += ["moonfall arms and lifts off the rover's pad to 6 m",
                  "the rover drives 45 m from the landing site to the moonbase apron (<= 0.6 m/s)",
                  f"moonfall climbs to {a:g} m above the base pad and flies to the first of {n} ring points, "
                  f"{r:g} m from the base centre",
                  "survey: moonfall flies the ring counter-clockwise with its forward camera on the base",
                  "return: once the rover is parked on the apron, moonfall flies back to 8 m over it",
                  "land on the rover's pad and latch: mission done"]
        ring = 2 * n * r * math.sin(math.pi / n)
        return {"skill": skill, "args": args, "steps": steps, "waypoints": n + 3,
                "path_m": round(ring + 2 * r, 0), "end": "hopper latched on the rover at the moonbase apron"}
    if skill == "reset":
        return {"skill": skill, "args": {}, "steps": ["restart Gazebo, both PX4s, the GUI and the HUD (~60 s)"],
                "waypoints": 0, "path_m": 0, "end": "reset"}
    return {"skill": skill, "args": {}, "steps": ["stop the running mission; hopper holds, rover stops"],
            "waypoints": 0, "path_m": 0, "end": "stopped"}


def parse(text, skills=None):
    """-> (plan, None) or (None, why). why is a needs-clarification message."""
    skills = skills if skills is not None else load_skills()
    t = " ".join(re.sub(r"^\s*(southpole|south pole)\s*[:,]\s*", "", text.lower()).replace("_", " ").split())
    for name, spec in skills.items():
        if any(re.search(p, t) for p in spec.get("phrases") or []):
            if name == "moonbase_mission":
                args, why = _mission_args(t, spec)
                if why:
                    return None, why
                return plan_for(name, args), None
            return plan_for(name, {}), None
    return None, ("southpole knows these skills: " + "; ".join(vocabulary(skills))
                  + '. For example "execute south pole moonbase mission", "moonbase survey at 25 m, 80 m radius", '
                  '"moonbase mission from here", "abort" or "reset".')
