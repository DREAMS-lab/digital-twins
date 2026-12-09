"""The moonfall skill vocabulary: plain-language instruction -> one typed skill.

The vocabulary is ../registry/skills.yaml (MOONFALL_REGISTRY overrides the
directory). parse() is deterministic and needs no model: the operations agent
upstream turns free text into these phrases, and this module only accepts what
the registry names, with its defaults and bounds. No ROS, no Gazebo.
"""
import math
import os
import re
from pathlib import Path

import yaml

REGISTRY = Path(os.environ.get("MOONFALL_REGISTRY", Path(__file__).resolve().parent.parent / "registry"))

NUMBER_RATE = re.compile(r"([+-]?\d+(?:\.\d+)?)\s*(?:deg(?:rees?)?\s*(?:/|per)\s*s(?:ec(?:ond)?)?|°\s*/\s*s|dps)\b")
RATE_KEY = re.compile(r"(?<!de-)(?<!de )\bspin\s*(?:dps|rate)?\s*(?:of|=|:)?\s*([+-]?\d+(?:\.\d+)?)\b")
CCW = re.compile(r"\b(counter[- ]?clockwise|anti[- ]?clockwise|ccw)\b")
CW = re.compile(r"\b(clockwise|cw)\b")
TRUTH = re.compile(r"\b(truth|ground[- ]truth|gazebo pose|without (the )?(camera|vision)|no vision|blind)\b")
VISION = re.compile(r"\b(vision|camera|tags?|apriltags?)\b")
FROM_HOLD = re.compile(r"\b(from|at) the hold\b|\b(skip|without|no) (the |an )?approach\b|\bapproach\s*(off|false|0)\b")
WITH_APPROACH = re.compile(r"\bwith (the |an )?approach\b|\bapproach\s*(on|true|1)\b")

# Parse the whole transfer clause: extracting just the first two numbers would
# silently turn ranges, unsupported axes, units or extra manoeuvres into a flight.
DESPIN = r"(?:de[- ]?spin|spin down|(?:stop|cancel|damp) (?:the )?(?:spin(?:ning)?|rotation))"
MOVE = r"(?:move|translate|advance|go|travel|fly)"
POST = r"post[- ]dock(?:ing)?"
FRAME = r"(?:in (?:the )?lvlh(?: frame)?|after (?:docking|capture)|once docked)"
AXIS = r"(?:forwards?|ahead|along[- ]track|up(?:wards?)?|radially (?:up|out(?:ward)?s?))"
WORD_NUMBERS = "zero one two three four five six seven eight nine ten".split()
METRES = r"(?:m|met(?:er|re)s?)"
NUMBER = r"[+-]?(?:\d+(?:\.\d*)?|\.\d+)(?:e[+-]?\d+)?"
DIST = rf"(?:{NUMBER}|{'|'.join(WORD_NUMBERS)})\s*(?:{METRES}\b)?"
LEG = rf"(?:({DIST})\s+({AXIS})|({AXIS})\s+(?:by\s+)?({DIST}))"
PAIR = re.compile(rf"{LEG}(?:\s*,\s*(?:and\s+)?|\s+\+\s+|\s+(?:and\s+)?(?:then\s+)?){LEG}")
OBJECT = r"(?:(?:the |both )?(?:docked |latched |combined )?(?:stack|pair|vehicles|spacecraft|craft|station)|it)"
TRANSFER = r"(?:(?:the |a )?(?:default )?(?:lvlh )?(?:transfer|translation|waypoint))"
POST_CUE = re.compile(rf"\b(?:{DESPIN}|{POST}|{MOVE}(?!\s+(?:(?:the|a) )?(?:interstellar|dock))|"
                      r"(?:lvlh )?transfer(?! to (?:the )?up camera)|translation|waypoint)\b")
TRANSFER_VERB = re.compile(rf"(?:(?:{MOVE})(?: {OBJECT})?(?: (?:to )?{TRANSFER})?|{TRANSFER})\b")
POST_HINT = re.compile(rf"\b(?:after docking|after capture|once docked|forwards?(?![- ](?:facing )?camera)|"
                       rf"upwards?|backwards?|downwards?|sideways|left|right)\b|{METRES}\s+(?:up|down)\b")
TRANSFER_HELP = ('For a post-dock transfer, say "despin and move 10 m forward and 1 m up" '
                 'or "post-dock transfer" for the default. Give one finite, nonnegative distance '
                 'for each axis, in metres.')


def _post_dock(text, params):
    cue = POST_CUE.search(text)
    if not cue:
        # A directional add-on that lacks an action must not become a plain dock.
        return (None, TRANSFER_HELP) if POST_HINT.search(text) else (None, None)
    if "post_dock" not in params:
        return None, "this registry has no post-dock transfer"
    before, clause = text[:cue.start()], text[cue.start():].rstrip(".! ")
    preamble = TRUTH.sub("", FROM_HOLD.sub("", before))
    if (re.search(r"\b(?:not|never|without|no|skip|don't|instead of|or|if|before docking|dock only)\b", preamble)
            or POST_HINT.search(re.sub(FRAME, "", preamble))):
        return None, TRANSFER_HELP
    # Docking options may follow the transfer, too ("... up from the hold").
    while True:
        old = clause
        clause = re.sub(rf"[, ]+(?:{FRAME}|{FROM_HOLD.pattern}|{WITH_APPROACH.pattern}|"
                        rf"on (?:ground )?truth|on vision|(?:at )?{NUMBER_RATE.pattern})$", "", clause)
        if clause == old:
            break
    named = re.match(rf"{POST}\b\s*[:=]?\s*", clause)
    if named:
        clause = clause[named.end():]
        # Also accept the registry/CLI spelling: post_dock [FORWARD, UP] or --post-dock F U.
        pair = re.fullmatch(rf"\[\s*({NUMBER})\s*,\s*({NUMBER})\s*\]", clause)
        pair = pair or re.fullmatch(rf"({NUMBER})\s+({NUMBER})", clause)
        if pair:
            values = list(map(float, pair.groups()))
            return (values, None) if all(math.isfinite(x) and x >= 0 for x in values) else (None, TRANSFER_HELP)
    despin = re.match(rf"{DESPIN}\b(?: {OBJECT})?", clause)
    if despin:
        clause = re.sub(r"^\s*[,;]?\s*(?:and |\+ )?(?:then )?", "", clause[despin.end():])
    verb = TRANSFER_VERB.match(clause)
    if verb:
        clause = re.sub(r"^\s*[:,]?\s*", "", clause[verb.end():])
    if not clause:
        if not verb:
            return None, TRANSFER_HELP  # De-spin alone does not authorize a translation.
        return list(params["post_dock"]["transfer_default"]), None
    pair = PAIR.fullmatch(clause)
    if not pair:
        return None, TRANSFER_HELP
    offsets = {}
    for val, axis, rev_axis, rev_val in (pair.groups()[:4], pair.groups()[4:]):
        axis = axis or rev_axis
        key = "forward" if axis.startswith(("forw", "ahead", "along")) else "up"
        token = re.sub(rf"\s*{METRES}$", "", (val or rev_val).strip())
        distance = WORD_NUMBERS.index(token) if token in WORD_NUMBERS else float(token)
        if key in offsets or not math.isfinite(distance) or distance < 0:
            return None, TRANSFER_HELP
        offsets[key] = distance
    return [offsets["forward"], offsets["up"]], None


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
    lo, hi = rate_spec.get("bounds", [-360.0, 360.0])
    min_abs = float(rate_spec.get("min_abs", 0.0))
    if not lo <= spin <= hi or abs(spin) < min_abs:
        return None, (f"a station spin of {spin:+g} deg/s is outside the mission limits "
                      f"({min_abs:g} to {hi:g} deg/s either way)")
    args = {"spin_dps": spin, "guidance": guidance, "approach": approach}
    post, why = _post_dock(text, params)
    if why:
        return None, why
    if post is not None:
        args["post_dock"] = post
    return args, None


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
        else:
            steps = ["reset the twin: station at the origin, moonfall 1.5 m below it, unlatched (~40 s)",
                     f"station spins up to {s:+g} deg/s ({sense} about +Z)",
                     "moonfall arms and holds 1.5 m below the belly port on the docking axis",
                     "moonfall matches the station's spin (yaw and rate)",
                     f"close along the axis on {'the up camera (AprilTags 10/11/12)' if vision else 'Gazebo truth'}",
                     "latch inside 10 cm / 30 deg, hold docked 20 s"]
        end, waypoints, path = "docked", (3 if a else 1), (11.5 if a else 1.33)
        if args.get("post_dock") is not None:
            forward, up = args["post_dock"]
            steps[-1] = "latch inside 10 cm / 30 deg and record the capture position"
            steps.extend(["de-spin the latched pair",
                          f"move its centre of mass {forward:g} m forward (+X) and {up:g} m up (+Z) "
                          "in LVLH relative to capture", "settle at the waypoint, still attached"])
            end, waypoints, path = "translated", waypoints + 1, path + math.hypot(forward, up)
        return {"skill": skill, "args": args, "steps": steps, "waypoints": waypoints,
                "path_m": round(path, 2) if math.isfinite(path) else None, "end": end}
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
