"""A turn step's own speed, in degrees per second.

`turn` takes an optional `turnRate_deg_s`: absent turns at the robot's own
rate, as before. The preview plans that turn no faster than the limit, and
the hub file sets the DriveBase's turn_rate before it -- and puts the robot's
own back before any later turn, toPoint and toPose included.
"""

import math

import pytest

from pythfinder import Pose, TrajectoryBuilder
from pythfinder.Export.driveModule import drive_module_text
from pythfinder.Export.driveProgram import (DEFAULT_TURN_RATE_DEG_S,
                                             compile_drive_program)
from pythfinder.Trajectory.robotConfig import FLL_ROBOT
from pythfinder.headless import build_run

from test_drive_program import ops, run_with


def built(deg = 180, pivot = "center", rate = None):
    builder = TrajectoryBuilder(Pose(), robot = FLL_ROBOT.copy())
    builder.turnToDeg(deg, pivot = pivot, max_rate_deg_s = rate)
    builder.build()

    return builder


def peak_rate_deg_s(builder):
    return max(abs(math.degrees(s.velocities.ANG_VEL)) for s in builder.states)


# --- the preview ------------------------------------------------------------

@pytest.mark.parametrize("pivot", ["center", "left", "right"])
def test_a_limited_turn_never_turns_faster_than_its_limit(pivot):
    assert peak_rate_deg_s(built(pivot = pivot, rate = 40)) <= 40 + 1e-6


def test_a_slower_turn_takes_longer_and_ends_in_the_same_place():
    normal, slow = built(), built(rate = 40)

    assert len(slow.states) > 2 * len(normal.states)
    assert slow.states[-1].pose.tuple() == pytest.approx(normal.states[-1].pose.tuple())


def test_a_limit_above_the_robots_own_rate_changes_nothing():
    normal, fast = built(), built(rate = 1000)

    assert len(fast.states) == len(normal.states)


def test_a_pivots_limit_is_still_capped_at_its_halved_rate():
    """A pivot's own ceiling is half a spin's (see AngularSegment), so a limit
    between the two must not lift it back up."""
    unlimited = built(pivot = "left")
    limited = built(pivot = "left", rate = DEFAULT_TURN_RATE_DEG_S * 0.9)

    assert len(limited.states) == len(unlimited.states)


@pytest.mark.parametrize("rate", [0, -30])
def test_the_builder_refuses_a_rate_that_is_not_a_speed(rate):
    with pytest.raises(ValueError):
        TrajectoryBuilder(Pose(), robot = FLL_ROBOT.copy()).turnToDeg(90, max_rate_deg_s = rate)


def test_build_run_plans_the_slower_turn():
    normal = build_run(run_with([{"type": "turn", "deg": 90}]))
    slow = build_run(run_with([{"type": "turn", "deg": 90, "turnRate_deg_s": 30}]))

    assert slow["ok"], slow["diagnostics"]
    assert slow["total_ms"] > 2 * normal["total_ms"]
    assert ".turnToDeg(90, max_rate_deg_s = 30)" in slow["builder_source"]


@pytest.mark.parametrize("step, message", [
    ({"type": "turn", "deg": 90, "turnRate_deg_s": 0}, "positive"),
    ({"type": "turn", "deg": 90, "turnRate_deg_s": "fast"}, "needs a speed"),
    ({"type": "drive", "cm": 20, "turnRate_deg_s": 30}, "Turn step"),
])
def test_a_bad_turn_speed_is_an_error_on_its_step(step, message):
    for result in (build_run(run_with([step])), compile_drive_program(run_with([step]))):
        assert not result["ok"]
        assert any(message in p["message"] and p["step"] == 0
                   for p in result["diagnostics"])


def test_a_turn_speed_no_slower_than_normal_is_a_warning():
    result = build_run(run_with([{"type": "turn", "deg": 90, "turnRate_deg_s": 200}]))

    assert result["ok"]
    assert any(p["level"] == "warning" and "no slower" in p["message"]
               for p in result["diagnostics"])


# --- the hub file -----------------------------------------------------------

def test_a_limited_turn_sets_the_rate_and_the_next_turn_restores_it():
    moves = compile_drive_program(run_with([
        {"type": "turn", "deg": 90, "turnRate_deg_s": 40},
        {"type": "turn", "deg": 180},
    ]))["moves"]

    assert [m["op"] for m in moves] == ["settings", "turn_to", "settings",
                                        "turn_to"]
    assert moves[0] == {"op": "settings", "turn_rate": 40.0}
    assert moves[2] == {"op": "settings", "turn_rate": DEFAULT_TURN_RATE_DEG_S}


def test_a_to_point_after_a_limited_turn_faces_its_target_at_the_normal_rate():
    """The hub keeps a turn_rate until told otherwise, and toPoint turns too."""
    moves = compile_drive_program(run_with([
        {"type": "turn", "deg": 90, "turnRate_deg_s": 40},
        {"type": "toPoint", "x": 0, "y": -40},
    ]))["moves"]

    second_turn = [i for i, m in enumerate(moves) if m["op"] == "turn_to"][1]

    assert moves[second_turn - 1] == {"op": "settings",
                                      "turn_rate": DEFAULT_TURN_RATE_DEG_S}


def test_two_limited_turns_in_a_row_set_the_rate_once():
    moves = compile_drive_program(run_with([
        {"type": "turn", "deg": 90, "turnRate_deg_s": 40},
        {"type": "turn", "deg": 0, "turnRate_deg_s": 40},
    ]))["moves"]

    assert [m["op"] for m in moves] == ["settings", "turn_to", "turn_to",
                                        "settings"]


def test_a_run_ending_on_a_limited_turn_hands_the_rate_back():
    moves = compile_drive_program(run_with(
        [{"type": "turn", "deg": 90, "turnRate_deg_s": 40}]))["moves"]

    assert moves[-1] == {"op": "settings", "turn_rate": DEFAULT_TURN_RATE_DEG_S}


def test_a_run_without_turn_speeds_has_no_turn_rate_settings():
    moves = compile_drive_program(run_with([
        {"type": "turn", "deg": 90}, {"type": "toPoint", "x": 0, "y": -40},
    ]))["moves"]

    assert not [m for m in moves if "turn_rate" in m]


def test_the_profiles_own_turn_rate_is_what_gets_restored():
    robot = {"name": "x",
             "planning": {"track_width_cm": 16, "max_velocity_cm_s": 64},
             "driveBase": {"wheel_diameter_mm": 56, "axle_track_mm": 160,
                           "straight_speed": 200, "straight_acceleration": 400,
                           "turn_rate": 120, "turn_acceleration": 300,
                           "use_gyro": True}}

    moves = compile_drive_program(run_with(
        [{"type": "turn", "deg": 90, "turnRate_deg_s": 40}], robot = robot))["moves"]

    assert moves[-1] == {"op": "settings", "turn_rate": 120.0}


def test_the_file_writes_the_turn_rate():
    result = drive_module_text(run_with(
        [{"type": "turn", "deg": 90, "turnRate_deg_s": 45, "pivot": "left"}]))

    assert result["ok"], result["diagnostics"]

    body = result["module_text"].split("def run(core):")[1]

    assert ("    drive.settings(turn_rate=45)\n"
            '    core.turn_to(90, 90, pivot="left")\n'
            "    drive.settings(turn_rate=150)") in body
    compile(result["module_text"], "run_x.py", "exec")
