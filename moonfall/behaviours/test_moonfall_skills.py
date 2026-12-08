"""python3 -m pytest moonfall/behaviours/test_moonfall_skills.py"""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))

import pytest  # noqa: E402

from moonfall_skills import load_skills, parse  # noqa: E402

SKILLS = load_skills()


@pytest.mark.parametrize("text", ["execute interstellar mission", "Execute Interstellar Mission!",
                                  "do the interstellar docking", "spin dock", "dock with the spinning station",
                                  "dock", "please run a docking",
                                  "reset the twin, spin the station at 10 deg/s, and have moonfall match the "
                                  "spin and dock to the belly port on its up camera"])
def test_mission_defaults(text):
    plan, why = parse(text, SKILLS)
    assert why is None
    assert plan["skill"] == "interstellar_mission"
    assert plan["args"] == {"spin_dps": 10.0, "guidance": "vision", "approach": True}
    assert plan["end"] == "docked" and len(plan["steps"]) == 8


@pytest.mark.parametrize("text,spin,guidance", [
    ("execute interstellar mission at 15 deg/s", 15.0, "vision"),
    ("interstellar mission clockwise", -10.0, "vision"),
    ("interstellar mission counter-clockwise at 5 degrees per second", 5.0, "vision"),
    ("interstellar mission at -12.5 deg/s on ground truth", -12.5, "truth"),
    ("interstellar mission, 15 dps cw, gazebo pose", -15.0, "truth"),
    ("interstellar docking on the camera at +5°/s", 5.0, "vision"),
    ("interstellar_mission", 10.0, "vision"),
    ("moonfall: interstellar_mission clockwise at 15 deg/s", -15.0, "vision"),
    ("interstellar_mission spin_dps -15.0 guidance truth", -15.0, "truth"),
])
def test_mission_args(text, spin, guidance):
    plan, why = parse(text, SKILLS)
    assert why is None
    assert plan["args"] == {"spin_dps": spin, "guidance": guidance, "approach": True}


@pytest.mark.parametrize("text,approach", [
    ("interstellar mission from the hold", False),
    ("execute interstellar mission, skip the approach", False),
    ("interstellar docking without approach at 15 deg/s", False),
    ("interstellar_mission approach false", False),
    ("interstellar mission with approach", True),
    ("interstellar_mission approach true guidance truth", True),
])
def test_mission_approach(text, approach):
    plan, why = parse(text, SKILLS)
    assert why is None and plan["skill"] == "interstellar_mission"
    assert plan["args"]["approach"] is approach
    assert len(plan["steps"]) == (8 if approach else 6)


@pytest.mark.parametrize("text", ["interstellar mission at 361 deg/s", "interstellar mission at 2 deg/s",
                                  "interstellar mission at -400 deg/s"])
def test_outside_limits(text):
    plan, why = parse(text, SKILLS)
    assert plan is None and "limits" in why


@pytest.mark.parametrize("text,spin", [("interstellar mission at 360 deg/s", 360.0),
                                       ("interstellar mission clockwise at 360 deg/s", -360.0),
                                       ("interstellar mission at 20 deg/s", 20.0)])
def test_spin_up_to_360(text, spin):
    plan, why = parse(text, SKILLS)
    assert why is None and plan["args"]["spin_dps"] == spin


@pytest.mark.parametrize("text,skill", [("abort", "abort"), ("stop the interstellar mission", "abort"),
                                        ("abort the docking", "abort"), ("RTL", "abort"), ("land", "abort"),
                                        ("hold", "abort"), ("reset the simulation", "reset"),
                                        ("restart the twin", "reset")])
def test_abort_reset(text, skill):
    plan, why = parse(text, SKILLS)
    assert why is None and plan["skill"] == skill


@pytest.mark.parametrize("text", ["fly 50 m east", "take a picture", "what is the weather"])
def test_unknown(text):
    plan, why = parse(text, SKILLS)
    assert plan is None and "interstellar_mission" in why
