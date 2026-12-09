"""python3 -m pytest moonfall/behaviours/test_moonfall_skills.py"""
import importlib.util
import json
import subprocess
import sys
import threading
import time
from pathlib import Path
from unittest.mock import Mock, mock_open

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


@pytest.mark.parametrize("text,offset", [
    ("despin and move 10 m forward and 1 m up", [10, 1]),
    ("dock; then de-spin the docked stack and translate forward 2.75 metres and up by .5 m", [2.75, .5]),
    ("after docking, stop the rotation and go one meter up, ten meters forward", [10, 1]),
    ("move 2 m along-track and 0 m radially outward after docking", [2, 0]),
    ("interstellar mission then move 0m up and +1e-2m forward in LVLH", [.01, 0]),
    ("post-dock transfer", [10, 1]),
    ("despin and translate", [10, 1]),
    ("interstellar mission with post-dock translation", [10, 1]),
    ("dock and transfer", [10, 1]),
    ("interstellar mission: post-dock waypoint, 0 m ahead and 0 m upwards", [0, 0]),
    ("interstellar_mission post_dock [3.25, 0]", [3.25, 0]),
    ("interstellar mission --post-dock 4 5", [4, 5]),
    ("dock; spin down the pair + then move 1 m up + 8 m ahead", [8, 1]),
])
def test_post_dock(text, offset):
    p, why = parse(text, SKILLS)
    assert why is None
    assert p["args"]["post_dock"] == offset
    assert p["end"] == "translated" and p["waypoints"] == 4 and len(p["steps"]) == 11
    assert "LVLH" in p["steps"][-2]


@pytest.mark.parametrize("text", [
    "dock then translate 10 m", "dock then move forward and up 1 m",
    "despin and move 1 m forward", "post-dock transfer 1 foot forward and 2 feet up",
    "despin and move -1 m forward and 1 m up", "despin and move 1 m forward and -2 m up",
    "despin and move nan m forward and 1 m up", "despin and move 1e999 m up and 1 m forward",
    "despin and move 1..5 m up and 1 m forward", "despin and move 1 or 2 m up and 1 m forward",
    "dock then move 1 m forward, 2 m up, then 3 m up", "dock then translate 1 m forward and 1 m forward",
    "dock then move 3 m left and 1 m up", "dock then move 10 cm forward and 1 meter up",
    "dock then move 1 m forward and 1 m up or abort", "dock without a post-dock transfer",
    "dock then don't despin and move", "dock then move 1-2 m forward and 1 m up",
    "interstellar mission, 10 m forward and 1 m up", "despin", "after docking do nothing",
    "post-dock de-spin", "before docking, despin and translate", "interstellar mission and transfer 1 metre sideways",
    "dock then move to", "dock 3 m up, then despin and move", "interstellar_mission post_dock [3, 5, 6]",
    "interstellar mission --post-dock -3 1",
])
def test_incomplete_or_ambiguous_transfer_never_becomes_a_dock(text):
    p, why = parse(text, SKILLS)
    assert p is None and "transfer" in why


@pytest.mark.parametrize("text", ["fly the interstellar mission", "fly a docking",
                                  "dock after approaching on the forward camera and its up camera"])
def test_no_false_transfer(text):
    p, why = parse(text, SKILLS)
    assert why is None and p["end"] == "docked" and "post_dock" not in p["args"]


def test_transfer_with_docking_options_and_abort():
    p, why = parse("moonfall: interstellar mission clockwise at 200 deg/s on truth; then "
                   "de-spin and move 3 m forward and 4 m up from the hold", SKILLS)
    assert why is None
    assert p["args"] == dict(approach=False, guidance="truth", spin_dps=-200, post_dock=[3, 4])
    assert len(p["steps"]) == 9 and p["waypoints"] == 2 and p["path_m"] == 6.33
    for cmd in ("abort", "please stop", "hold", "RTL", "land"):
        assert parse(cmd + " the post-dock transfer", SKILLS)[0]["end"] == "stopped"


@pytest.fixture
def supervisor(monkeypatch):
    """Run real planning, launch and monitoring code without a ROS or Gazebo node."""
    for name in ("numpy", "rclpy", "rclpy.node", "std_msgs.msg", "gz.transport13",
                 "gz.msgs10.stringmsg_pb2", "moonfall_common"):
        monkeypatch.setitem(sys.modules, name, Mock(Node=object))
    spec = importlib.util.spec_from_file_location("supervisor_under_test", Path(__file__).with_name("moonfall_supervisor.py"))
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    node = module.Supervisor.__new__(module.Supervisor)
    node.skills, node.lock, node.phase, node.mission = SKILLS, threading.RLock(), "idle", None
    node._publish_status = Mock()
    return module, node


@pytest.mark.parametrize("transfer,approach", [(False, False), (False, True), (True, False), (True, True)])
def test_preview_then_launch(supervisor, monkeypatch, transfer, approach):
    module, node = supervisor
    text = "dock" + ("" if approach else " from the hold") + (" then despin and move" if transfer else "")
    popen = Mock()
    monkeypatch.setattr(module.subprocess, "Popen", popen)
    monkeypatch.setattr(module.threading, "Thread", Mock())
    monkeypatch.setattr(module, "open", mock_open(), raising=False)
    preview = {}
    node._instruction(preview, text, True)
    popen.assert_not_called()
    ack = {}
    node._instruction(ack, text, False)
    assert preview["result"] == "dry_run" and ack["result"] == "in_progress" and ack["plan"] == preview["plan"]
    command, = popen.call_args.args
    assert command == ["bash", module.DOCK_SH] + (["--post-dock", "10.0", "1.0"] if transfer else [])
    assert popen.call_args.kwargs["start_new_session"] is True
    assert popen.call_args.kwargs["env"]["APPROACH"] == str(int(approach))


@pytest.mark.parametrize("transfer,verdict,stopped,expected", [
    (False, "docked", False, "completed"), (True, "translated", False, "completed"),
    (True, "docked", False, "failed"), (False, "translated", False, "failed"),
    (True, "post_timeout", False, "failed"), (True, "translated", True, "stopped"),
    (True, None, False, "failed"),
])
def test_follow_requires_requested_terminal(supervisor, tmp_path, monkeypatch, transfer, verdict, stopped, expected):
    module, node = supervisor
    node.last = {"id": "abort" if stopped else "flight"}
    log, out = tmp_path / "run.jsonl", tmp_path / "controller.out"
    row = dict(stage="settle", post_pos_err=.01, post_speed=.007, post_rate_dps=.1,
               post_truth_err=.02, post_displacement=[9.99, .01, 1.0], dock="attached")
    log.write_text(json.dumps(row if transfer else {"stage": "docked"}) + "\n")
    out.write_text("progress: RESULT translated (0, 0)\n"
                   + (f"RESULT {verdict} (2e-05, 0.3)\n" if verdict else ""))
    mission = dict(ack={"id": "flight"}, skill="interstellar_mission", tag="test", t0=time.time(),
                   log=str(log), out=str(out), args={"post_dock": [10, 1]} if transfer else {})
    if stopped:
        mission["stopped"] = "aborted by operator"
    monkeypatch.setattr(module.subprocess, "run", Mock())
    monkeypatch.setattr(module.time, "sleep", Mock())
    proc = Mock(returncode=0)
    proc.poll.side_effect = [None, 0]
    node._follow(proc, mission)
    assert node.done["result"] == expected
    if expected == "completed":
        assert node.last["terminal"] == verdict
        assert node.last["attach_truth"] == (2e-05, .3)
    if transfer and expected == "completed":
        assert node.last["post_dock_telemetry"] == row
        assert "COM displacement" in node.last["message"]
    if stopped:
        assert node.last == {"id": "abort"}  # background finish cannot overwrite the abort ack


@pytest.mark.parametrize("opts,legacy_post,supervised,approach,ok", [
    ([], "", True, "1", True), (["--post-dock", ".25", "0"], "", True, "0", True),
    ([], "--post-dock 3 4", False, "0", True), ([], "--post-dock 3 4", True, "0", False),
    ([], "--post 3 4", True, "1", False), (["--post-dock", "1", "2"], "--post-dock 3 4", False, "0", False),
    (["--post-dock", "-2", "1"], "", False, "0", False), (["--post-dock", "1"], "", False, "1", False),
    (["--post-dock", "1", "nan"], "", False, "1", False), (["--post-dock", "inf", "0"], "", False, "1", False),
])
def test_runner_argv(opts, legacy_post, supervised, approach, ok):
    # Execute the shipped shell script with functions replacing simulator/ROS
    # and filesystem operations. Real bash expansion and numeric validation run.
    runner = Path(__file__).resolve().parents[1] / "run_dock.sh"
    harness = """
source() { :; }; cd() { :; }; mkdir() { :; }; pkill() { :; }; sleep() { :; }
stop_moonfall.sh() { echo RESET >&2; }; start_moonfall.sh() { :; }; moonfall_hud.sh() { :; }
timeout() { shift 3; printf '%s\\n' "$@"; }
python3() { if [[ $1 == -c ]]; then command python3 "$@"; fi; }
script=$1; shift; builtin source "$script" "$@"
"""
    out = subprocess.run(["bash", "-c", harness, "test", str(runner), *opts],
                         env={"PATH": "/usr/bin:/bin", "APPROACH": approach, "SPIN": "-15",
                              "VISION": "1", "MOONFALL_SUPERVISED": str(int(supervised)),
                              "DOCK_ARGS": "--dither " + legacy_post}, capture_output=True, text=True)
    if ok:
        assert out.returncode == 0
        args = out.stdout.splitlines()
        assert args == (["python3", "moonfall_dock.py", "--spin", "-15", "--vision"]
                        + (["--no-approach"] if approach == "0" else []) + ["--dither", *opts, *legacy_post.split(),
                           "--log", "/root/moonfall/runs/try.jsonl"])
    else:
        assert out.returncode == 2 and "RESET" not in out.stderr


def test_result_before_abnormal_exit_is_not_completion(supervisor, tmp_path):
    module, node = supervisor
    log, out = tmp_path / "run.jsonl", tmp_path / "controller.out"
    log.write_text('{"stage":"settle","dock":"attached"}\n')
    out.write_text("RESULT translated (0.02, 0.3)\n")
    node.last = {"id": "test"}
    mission = dict(ack={"id": "test"}, skill="interstellar_mission", tag="test", t0=time.time(),
                   log=str(log), out=str(out), args={"post_dock": [10, 1]})
    proc = Mock(returncode=134)
    proc.poll.return_value = 134
    node._follow(proc, mission)
    assert node.done["result"] == "failed"
    assert "exit 134" in node.done["message"]
