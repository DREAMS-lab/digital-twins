"""python3 -m pytest lunar_south_pole/ops/test_lunar_skills.py"""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))

import pytest  # noqa: E402

from lunar_skills import load_skills, parse  # noqa: E402

SKILLS = load_skills()
DEFAULTS = {"alt_m": 20.0, "radius_m": 65.0, "points": 12, "reset": True}


@pytest.mark.parametrize("text", ["execute south pole moonbase mission", "execute soutpole moonbase mission",
                                  "Execute Southpole Moonbase Mission!", "moonbase mission", "moon base survey",
                                  "survey the lunar base", "run the south pole mission",
                                  "southpole: moonbase_mission", "please survey the moonbase"])
def test_mission_defaults(text):
    plan, why = parse(text, SKILLS)
    assert why is None
    assert plan["skill"] == "moonbase_mission"
    assert plan["args"] == DEFAULTS
    assert len(plan["steps"]) == 7 and plan["waypoints"] == 15


@pytest.mark.parametrize("text,args", [
    ("moonbase survey at 25 m, 80 m radius", {"alt_m": 25.0, "radius_m": 80.0}),
    ("moonbase mission at 80 m radius", {"radius_m": 80.0}),
    ("moonbase mission 15 m high with 16 points", {"alt_m": 15.0, "points": 16}),
    ("moonbase_mission alt_m 12 radius_m 70 points 8", {"alt_m": 12.0, "radius_m": 70.0, "points": 8}),
    ("moonbase mission from here", {"reset": False}),
    ("moonbase mission without a reset at 30 m", {"reset": False, "alt_m": 30.0}),
    ("moonbase_mission reset false", {"reset": False}),
    ("reset the twin, have the rover drive from the landing site to the moonbase apron while moonfall lifts "
     "off, flies a 12-point survey ring 65 m round the base at 20 m with its camera on it, then lands back "
     "on the parked rover", {}),
])
def test_mission_args(text, args):
    plan, why = parse(text, SKILLS)
    assert why is None and plan["skill"] == "moonbase_mission"
    assert plan["args"] == {**DEFAULTS, **args}
    assert len(plan["steps"]) == (7 if plan["args"]["reset"] else 6)


@pytest.mark.parametrize("text,key", [("moonbase mission at 50 m", "alt_m"),
                                      ("moonbase mission at 40 m radius", "radius_m"),
                                      ("moonbase mission with 4 points", "points")])
def test_outside_envelope(text, key):
    plan, why = parse(text, SKILLS)
    assert plan is None and key in why and "envelope" in why


@pytest.mark.parametrize("text,skill", [("abort", "abort"), ("stop the moonbase mission", "abort"),
                                        ("hold", "abort"), ("Halt!", "abort"),
                                        ("reset the simulation", "reset"), ("restart the twin", "reset")])
def test_abort_reset(text, skill):
    plan, why = parse(text, SKILLS)
    assert why is None and plan["skill"] == skill


@pytest.mark.parametrize("text", ["fly 50 m east", "take a picture", "what is the weather", "go to the south pole"])
def test_unknown(text):
    plan, why = parse(text, SKILLS)
    assert plan is None and "moonbase_mission" in why
