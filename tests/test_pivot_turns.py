"""A turn that pivots on one wheel instead of spinning in place.

`turn` takes an optional `pivot`: absent (or "center") spins around the middle
of the axle, as every turn did before; "left" or "right" holds that wheel
still and drives the other, so the robot swings around the held wheel and
ends up somewhere else as well as facing somewhere else. See
angularSegment.py for the geometry.
"""

import math

import pytest

from pythfinder import Pose, TrajectoryBuilder
from pythfinder.Export.driveModule import drive_module_text
from pythfinder.Export.driveProgram import compile_drive_program
from pythfinder.Trajectory.robotConfig import FLL_ROBOT
from pythfinder.headless import build_run

from test_drive_program import assert_end_poses_match, ops, run_with


TRACK = FLL_ROBOT.kinematics.track_width
R = TRACK / 2


def built(deg, pivot, reversed_ = False, head = 0):
    builder = TrajectoryBuilder(Pose(0, 0, head), robot = FLL_ROBOT.copy())
    builder.turnToDeg(deg, reversed = reversed_, pivot = pivot)
    builder.build()

    return builder


def wheel_speeds(builder):
    """(left, right) for every state, robot-centric, as the export sees them."""
    kinematics = builder.kinematics
    speeds = []

    for state in builder.states:
        left, right = kinematics.inverse(
            state.velocities.field_to_robot(state.pose))[:2]
        speeds.append((left.VELOCITY, right.VELOCITY))

    return speeds


# --- the motion itself ------------------------------------------------------

@pytest.mark.parametrize("pivot, held", [("left", 0), ("right", 1)])
@pytest.mark.parametrize("deg", [90, -90, 45, -135])
def test_the_held_wheel_never_moves(pivot, held, deg):
    speeds = wheel_speeds(built(deg, pivot))

    assert all(abs(pair[held]) < 1e-9 for pair in speeds)
    assert any(abs(pair[1 - held]) > 1 for pair in speeds)


@pytest.mark.parametrize("pivot, deg, forwards", [
    ("right", 90, True),     # right wheel held, clockwise: forwards
    ("right", -90, False),
    ("left", -90, True),     # left wheel held, anticlockwise: forwards
    ("left", 90, False),
])
def test_which_wheel_and_which_way_decide_forwards_or_backwards(pivot, deg, forwards):
    moving = 0 if pivot == "right" else 1
    speeds = wheel_speeds(built(deg, pivot))
    peak = max((pair[moving] for pair in speeds), key = abs)

    assert (peak > 0) == forwards


@pytest.mark.parametrize("pivot", ["left", "right"])
@pytest.mark.parametrize("deg", [90, -90, 30, 180])
def test_the_robot_stays_half_a_track_from_the_held_wheel(pivot, deg):
    """Facing 0 means forwards is +x and the robot's right is +y, so the held
    wheel starts at (0, +R) for "right" and (0, -R) for "left"."""
    builder = built(deg, pivot)
    wheel = (0, R if pivot == "right" else -R)

    for state in builder.states[::50] + [builder.states[-1]]:
        distance = math.hypot(state.pose.x - wheel[0], state.pose.y - wheel[1])
        assert distance == pytest.approx(R, abs = 1e-6)


def test_a_quarter_pivot_on_the_right_wheel_ends_ahead_and_to_the_right():
    end = built(90, "right").states[-1].pose

    assert (end.x, end.y) == pytest.approx((R, R))
    assert end.head == pytest.approx(90)


def test_the_long_way_round_ends_in_the_same_place():
    """Where a pivot ends depends on the heading alone, not how it got there."""
    short = built(90, "right").states[-1].pose
    long_ = built(90, "right", reversed_ = True).states[-1].pose

    assert (long_.x, long_.y, long_.head) == pytest.approx((short.x, short.y, short.head))


def test_center_is_the_spin_every_turn_already_was():
    spin = built(90, None)
    center = built(90, "center")

    assert [s.pose.tuple() for s in spin.states] == [s.pose.tuple() for s in center.states]
    assert spin.states[-1].pose.x == 0 and spin.states[-1].pose.y == 0


def test_the_moving_wheel_is_no_faster_than_in_a_spin():
    spin_peak = max(abs(left) for left, _ in wheel_speeds(built(180, "center")))
    pivot_peak = max(abs(left) for left, _ in wheel_speeds(built(180, "right")))

    assert pivot_peak <= spin_peak * 1.0001


def test_an_unknown_pivot_is_refused():
    with pytest.raises(ValueError, match = "pivots on one of"):
        TrajectoryBuilder(Pose(), robot = FLL_ROBOT.copy()).turnToDeg(90, pivot = "middle")


# --- the planner's run description ------------------------------------------

def test_build_run_reports_an_unknown_pivot_on_its_step():
    result = build_run(run_with([{"type": "turn", "deg": 90, "pivot": "up"}]))

    assert not result["ok"]
    assert any(problem["step"] == 0 for problem in result["diagnostics"])


def test_the_python_view_names_the_pivot():
    result = build_run(run_with([{"type": "turn", "deg": 90, "pivot": "left",
                                  "reversed": True}]))

    assert ".turnToDeg(90, pivot = 'left', reversed = True)" in result["builder_source"]


@pytest.mark.parametrize("pivot", ["left", "right"])
@pytest.mark.parametrize("deg, reversed_", [(90, False), (-60, False), (90, True)])
def test_a_step_after_a_pivot_starts_where_the_pivot_left_the_robot(pivot, deg, reversed_):
    """The DriveBase compiler tracks pose by trigonometry, not by building the
    trajectory -- so a pivot that it forgot moves the robot would send every
    later toPoint/toPose off from the wrong place."""
    assert_end_poses_match(run_with([
        {"type": "turn", "deg": deg, "pivot": pivot, "reversed": reversed_},
        {"type": "toPoint", "x": 0, "y": -40},
        {"type": "toPose", "x": -20, "y": -60, "head": 45, },
    ]))


# --- what ends up on the hub ------------------------------------------------

def test_the_move_carries_the_pivot_only_when_there_is_one():
    pivoted = ops(compile_drive_program(run_with(
        [{"type": "turn", "deg": 90, "pivot": "left"}])), "turn_to")
    spun = ops(compile_drive_program(run_with(
        [{"type": "turn", "deg": 90, "pivot": "center"}])), "turn_to")

    assert pivoted == [{"op": "turn_to", "deg": 90.0, "by": 90.0, "pivot": "left"}]
    assert spun == [{"op": "turn_to", "deg": 90.0, "by": 90.0}]


def test_the_file_asks_the_hub_to_pivot():
    result = drive_module_text(run_with([{"type": "turn", "deg": 90,
                                          "pivot": "right"}]))

    assert result["ok"], result["diagnostics"]
    assert '    core.turn_to(90, 90, pivot="right")' in result["module_text"]
    compile(result["module_text"], "run_x.py", "exec")


def profile(track_width_cm, axle_track_mm):
    return {"name": "x",
            "planning": {"track_width_cm": track_width_cm, "max_velocity_cm_s": 64},
            "driveBase": {"wheel_diameter_mm": 56, "axle_track_mm": axle_track_mm,
                          "straight_speed": 200, "straight_acceleration": 400,
                          "turn_rate": 150, "turn_acceleration": 300,
                          "use_gyro": True}}


def test_a_pivot_warns_when_the_two_track_widths_disagree():
    """The hub swings around half its axle track, the planner around half its
    track width -- different numbers mean the robot ends up off the drawing."""
    steps = [{"type": "turn", "deg": 90, "pivot": "left"},
             {"type": "turn", "deg": 0, "pivot": "right"}]

    warned = compile_drive_program(run_with(steps, robot = profile(16, 165.8)))
    agreed = compile_drive_program(run_with(steps, robot = profile(16.58, 165.8)))

    warnings = [p for p in warned["diagnostics"] if "axle track" in p["message"]]

    assert len(warnings) == 1 and warnings[0]["step"] == 0
    assert not [p for p in agreed["diagnostics"] if "axle track" in p["message"]]


def test_a_spin_never_warns_about_the_track_width():
    result = compile_drive_program(run_with([{"type": "turn", "deg": 90}],
                                            robot = profile(16, 165.8)))

    assert not [p for p in result["diagnostics"] if "axle track" in p["message"]]
