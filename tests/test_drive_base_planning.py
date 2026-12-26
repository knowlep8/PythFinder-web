"""Step 6.7: the preview is planned at the profile's own DriveBase numbers,
the ones the hub drives with, rather than the library's defaults."""

import math

import pytest

from pythfinder import Constraints, Constraints2D, Point, Pose, TrajectoryBuilder
from pythfinder.Trajectory.robotConfig import FLL_ROBOT
from pythfinder.headless import build_run, robot_from_description

from test_drive_program import run_with


def robot(**drive_base):
    return {"name": "x",
            "planning": {"track_width_cm": 16, "max_velocity_cm_s": 64.3},
            "driveBase": dict({"wheel_diameter_mm": 56, "axle_track_mm": 160,
                               "straight_speed": 200, "straight_acceleration": 400,
                               "turn_rate": 150, "turn_acceleration": 300,
                               "use_gyro": True}, **drive_base)}


def ms(steps, **drive_base):
    result = build_run(run_with(steps, robot = robot(**drive_base)))
    assert result["ok"], result["diagnostics"]

    return result["total_ms"]


DRIVE = [{"type": "drive", "cm": 100}]
TURN = [{"type": "turn", "deg": 180}]
PIVOT = [{"type": "turn", "deg": 180, "pivot": "left"}]


def trapezoid_ms(distance, speed, acceleration):
    return 1000 * (distance / speed + speed / acceleration)


@pytest.mark.parametrize("steps, expected", [
    (DRIVE, trapezoid_ms(100, 20, 40)),
    (TURN, trapezoid_ms(180, 150, 300)),
    # held by straight_speed and straight_acceleration, 8cm from the wheel
    (PIVOT, trapezoid_ms(180, math.degrees(20 / 8), math.degrees(40 / 8))),
])
def test_a_step_takes_as_long_as_the_drive_base_numbers_say(steps, expected):
    assert ms(steps) == pytest.approx(expected, abs = 10)


@pytest.mark.parametrize("steps, faster", [
    (DRIVE, {"straight_speed": 300}), (DRIVE, {"straight_acceleration": 800}),
    (TURN, {"turn_rate": 250}), (TURN, {"turn_acceleration": 600}),
    (PIVOT, {"straight_speed": 300, "turn_rate": 200}),
])
def test_raising_a_number_shortens_the_run(steps, faster):
    assert ms(steps, **faster) < ms(steps)


@pytest.mark.parametrize("steps, field, normal", [
    (DRIVE, "speedLimit_cm_s", 20), (TURN, "turnRate_deg_s", 150)])
def test_a_little_above_or_below_normal_shows(steps, field, normal):
    at = lambda speed: ms([dict(steps[0], **{field: speed})])

    assert at(normal * 0.9) > ms(steps) > at(normal * 1.1)
    assert at(normal) == ms(steps)


def test_a_faster_pivot_shows():
    assert ms([dict(PIVOT[0], turnRate_deg_s = 200)]) < ms(PIVOT)


def test_a_normal_speed_past_the_top_speed_is_planned_at_the_top():
    limits = robot_from_description(robot(straight_speed = 5000, turn_rate = 5000)).constraints

    assert limits.linear.MAX_VEL == 64.3
    assert limits.angular.MAX_VEL == pytest.approx(64.3 / 8)
    assert limits.pivot.MAX_VEL == pytest.approx(64.3 / 16)


@pytest.mark.parametrize("key", ["straight_speed", "straight_acceleration",
                                 "turn_rate", "turn_acceleration"])
def test_a_zero_is_an_error_not_a_crash(key):
    result = build_run(run_with(DRIVE, robot = robot(**{key: 0})))

    assert not result["ok"]
    assert key.replace("_", " ") in result["diagnostics"][0]["message"]


@pytest.mark.parametrize("steps", [
    DRIVE + PIVOT + DRIVE,
    TURN + DRIVE,
    [{"type": "wait", "ms": 200}] + PIVOT + DRIVE,
    [{"type": "toPose", "x": 40, "y": 60, "head": 90}] + DRIVE,
    [dict(DRIVE[0], speedLimit_cm_s = 40)] + TURN + DRIVE,
    [{"type": "toPoint", "x": 60, "y": 60, "speedLimit_cm_s": 40}] + DRIVE,
])
def test_the_chain_view_takes_as_long_as_the_preview(steps):
    result = build_run(run_with(steps, robot = robot()))
    assert result["ok"], result["diagnostics"]

    source = "\n".join(line for line in result["builder_source"].split("\n")
                       if not line.startswith("#"))
    source = (source.replace("TrajectoryBuilder(sim, ", "TrajectoryBuilder(")
                    .replace(", FLL_FIELD)", ", robot=FLL_ROBOT)"))
    trajectory = eval(source, {
        "TrajectoryBuilder": TrajectoryBuilder, "Pose": Pose, "Point": Point,
        "FLL_ROBOT": FLL_ROBOT.copy(), "Constraints": Constraints,
        "Constraints2D": Constraints2D})

    assert trajectory.TIME == pytest.approx(result["total_ms"], abs = 5)
