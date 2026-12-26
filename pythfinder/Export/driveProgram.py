"""Compile a run description into a flat move list for Pybricks' DriveBase.

Step 5.4 of docs/web-planner.md. Nothing the planner can build is a curve --
on a tank drive, PointSegment and PoseSegment force tangent = True and
linear_head = False (docs/web-planner.md, step 1.1's own finding), so every
step is already straight lines and turns in place. `build_run` (headless.py)
turns a run description into a recorded trajectory -- wheel powers and a
heading every few milliseconds, played back against the clock. This module
turns the same description into the *moves themselves*: `straight(mm)`,
`turn_to(deg)`, `wait(ms)`, an attachment action, an arm call, or a
`settings()` speed change. Generating the Python text those moves become is
step 5.5, not this one -- everything here is plain, JSON-shaped dicts.

Pose is tracked here on the PC, by plain trigonometry, in the planner's own
field convention (head 0 faces up the field, increasing clockwise as drawn --
docs/web-planner.md, step 2.3). A `turn_to` move carries the absolute heading
to turn *to* -- but also, as "by", the signed amount the library itself would
turn: shortest path normally, the long way round when `turn`'s own `reversed`
asks for it (angularSegment.py picks find_longest_path over find_shortest_path
for exactly that reason). The two can reach the *same* absolute heading by
very different physical sweeps -- 90 degrees clockwise is a different arc of
the mat than 270 the other way, even though a robot ends up facing the same
way either way -- so `deg` alone would silently throw that difference away.
Picking *how* to spin to match `by` (direction, and magnitude past 180) is
still the hub's own job -- step 5.6 -- `by` only says what was planned.

No RobotConfig, no TrajectoryBuilder, no acceleration profile: unlike
build_run, this never has to know how fast the robot can go, only where it
ends up. That is the whole point of handing motion to the DriveBase -- the
firmware picks the speeds; the planner only has to describe the shape.

`build_run` is the reference this is checked against: tests/test_drive_program.py
builds the same run both ways and compares the end pose and the order actions
fire in.
"""

import math

from pythfinder.Components.BetterClasses.mathEx import (find_longest_path,
                                                         find_shortest_path,
                                                         normalize_degres)
from pythfinder.Trajectory.diagnostics import Diagnostic
from pythfinder.Trajectory.Segments.Primitives.angularSegment import check_pivot
from pythfinder.headless import (_arm_command, cap_at_top_speed,
                                 pose_from_description, robot_from_description,
                                 speed_limit_of, STEP_TYPES,
                                 top_speed_cm_s, top_turn_rate_deg_s,
                                 turn_rate_of)


# Below this many mm / ms / degrees, two numbers are the same number: nothing
# a robot could act on, only the float error atan2 and hypot leave behind.
MM_EPSILON = 1e-6
CM_EPSILON = 1e-6
MS_EPSILON = 1e-6
HEADING_EPSILON_DEG = 1e-6

# How far apart, in mm, the planner's track width and the DriveBase's axle
# track can be before a pivot is worth a warning: the hub swings the robot
# around a circle of half the axle track, the planner around half the track
# width, and where they differ the robot ends up somewhere the plan did not.
PIVOT_TRACK_MISMATCH_MM = 1.0

# mm/s a run drives at once nothing overrides it. Read from the robot's own
# DriveBase numbers when it has them (step 5.3's nested "driveBase" shape);
# this is the fallback for a run whose "robot" is "fll_team", the pre-5.3
# bare-numbers shape, or a named profile saved before 5.3 -- none of which
# carry a straight_speed to read. It is the placeholder team robot's own
# number (web/src/profiles.ts, TEAM_ROBOT.driveBase.straight_speed), itself
# not yet a measurement -- see that file's own comment.
DEFAULT_STRAIGHT_SPEED_MM_S = 200.0

# deg/s a turn runs at once nothing overrides it -- the same fallback rule as
# DEFAULT_STRAIGHT_SPEED_MM_S, for the DriveBase's turn_rate. 150 is both the
# placeholder team robot's own driveBase.turn_rate (web/src/profiles.ts) and
# the planner's own angular limit (constraints.py), so a run without one is
# previewed and driven at the same rate.
DEFAULT_TURN_RATE_DEG_S = 150.0


def compile_drive_program(run: dict) -> dict:
    """Turn a described run into a flat move list, plus what went wrong.

    Takes the same run description build_run takes. Returns

        {"ok": bool, "moves": [...], "diagnostics": [...], "end_pose": {...}}

    -- the diagnostics-as-data shape build_run itself returns (step 1.6),
    because most of what can go wrong here is an ordinary planning mistake,
    not something to raise an exception for. "moves" is the payload, a flat
    list of plain dicts:

        {"op": "straight", "mm": 250.0, "then": "none" | "stop"}
        {"op": "turn_to", "deg": 90.0, "by": -270.0}
        {"op": "wait", "ms": 600}
        {"op": "action", "id": "a1", "do": {...}, "label": "Left arm down"}
        {"op": "arm", "motor": "leftTask", "call": "run_angle",
         "speed": 500, "angle": 90, "wait": True, "label": None}
        {"op": "settings", "straight_speed": 200.0}

    An action move carries its own "do" and "label" -- unlike a build_run
    marker, which is only ever an id, leaving the hub file (build_run's own
    caller) to look the rest up afterwards -- so this list is everything
    step 5.5 needs to generate code, with no second walk over the original
    run.

    A turn_to's "by" is the signed rotation the library itself plans, in
    the same clockwise-positive convention as every heading here -- not
    always the shorter way round to "deg". `turn`'s own `reversed` asks
    angularSegment.py for find_longest_path instead of find_shortest_path,
    which can reach the *same* absolute heading by sweeping the *opposite*
    direction through most of a full circle -- 90 degrees clockwise from 0
    is a different arc of the mat than 270 degrees the other way, even
    though both end up facing 90. "deg" alone cannot tell those apart, which
    is what "by" is for; see _Moves.turn_to and the module docstring above.

    "end_pose" is the planned pose this run finishes at -- not part of the
    plan's own move shape, but cheap to return and exactly what
    tests/test_drive_program.py checks against build_run's own end pose.

    An action placed in *time* is refused with an error
    diagnostic rather than guessed at, on every step alike -- drive, turn,
    toPoint, toPose, and (since step 5.2) wait too. build_run's own rejection
    of "ms" landed alongside this: one rule now, not this module refusing it
    on a moving step while build_run still allowed it inside a wait. Nothing
    is lost by refusing it on a wait as well -- canCarryActions in
    runEditor.ts never lets the editor attach an action to a wait or an
    armStep in the first place, so this only ever fires for a hand-edited or
    pre-5.2 saved run. See _emit_wait and _reject_actions.
    """
    diagnostics = []
    normal_speed = _normal_straight_speed_mm_s(run.get("robot"))
    normal_turn_rate = _normal_turn_rate_deg_s(run.get("robot"))
    moves = _Moves(normal_speed, normal_turn_rate)

    # only a pivot needs it, and only the first pivot checks it against the
    # DriveBase -- see _pivot_track_width
    track_width_cm = None

    start = pose_from_description(run.get("start"))
    x, y, head = start.x, start.y, normalize_degres(start.head)

    steps = run.get("steps", [])

    if not steps:
        diagnostics.append(Diagnostic.error(
            "this run has no steps in it, so there is nothing to drive",
            suggestion = "add a move, a turn or a wait").as_dict())

        return {"ok": False, "moves": [], "diagnostics": diagnostics,
                "end_pose": {"x": x, "y": y, "head": head}}

    for index, step in enumerate(steps):
        if not isinstance(step, dict):
            diagnostics.append(Diagnostic.error(
                "this step is not something the robot knows how to do",
                step = index).as_dict())
            continue

        kind = step.get("type")

        # Step 6.1: a limit is the speed for this step's whole straight part,
        # and the robot's own speed is the "limit" of every other one -- see
        # _Moves.speed for why that is all a limit ever needs.
        limit_cm_s, problem = speed_limit_of(step, index)

        if problem is not None:
            diagnostics.append(problem.as_dict())

        # the preview reports this same warning, so it is not repeated here
        limit_cm_s, _ = cap_at_top_speed(
            limit_cm_s, top_speed_cm_s(run.get("robot")), "cm/s", index)

        leg_speed = normal_speed if limit_cm_s is None else limit_cm_s * 10

        # the same, for a turn step's own rate -- a °/s limit, not cm/s
        turn_rate_deg_s, problem = turn_rate_of(step, index)

        if problem is not None:
            diagnostics.append(problem.as_dict())

        turn_rate_deg_s, _ = cap_at_top_speed(
            turn_rate_deg_s,
            top_turn_rate_deg_s(run.get("robot"), step.get("pivot")),
            "°/s", index)

        try:
            if kind == "drive":
                cm = float(step["cm"])
                sign = -1 if cm < 0 else 1

                _emit_leg(moves, diagnostics, step, index, abs(cm), sign,
                         head, leg_speed)

                rad = math.radians(head)
                x += cm * math.cos(rad)
                y += cm * math.sin(rad)

            elif kind == "turn":
                # 'reversed' picks find_longest_path over find_shortest_path
                # in angularSegment.py -- not just a different way to spin to
                # the same place, but a different physical sweep of the mat,
                # so it has to ride along as "by", not be thrown away here.
                raw_target = float(step["deg"])
                reversed_ = bool(step.get("reversed", False))
                pivot = check_pivot(step.get("pivot"))

                by = (find_longest_path(raw_target, head) if reversed_ else
                     find_shortest_path(raw_target, head))
                target = normalize_degres(head + by)

                _process_turn_actions(moves, diagnostics, step, index)

                if abs(by) > HEADING_EPSILON_DEG:
                    if pivot != "center":
                        if track_width_cm is None:
                            track_width_cm = _pivot_track_width(
                                run.get("robot"), diagnostics, index)

                        moves.speed(_pivot_straight_speed_mm_s(
                            turn_rate_deg_s, normal_turn_rate, normal_speed,
                            track_width_cm))

                    moves.turn_to(target, by, pivot, turn_rate_deg_s)

                    # A pivot swings the middle of the axle around the held
                    # wheel, so unlike a spin it moves the robot -- and every
                    # later toPoint/toPose aims from where it ends up.
                    if pivot != "center":
                        x, y = _pivot_end(x, y, head, target, pivot,
                                          track_width_cm)

                head = target

            elif kind == "wait":
                ms_len = int(step["ms"])

                _reject_actions(diagnostics, step, index)
                _emit_wait(moves, ms_len)

            elif kind == "armStep":
                _emit_arm(moves, diagnostics, step, index)

            elif kind == "toPoint":
                target_x, target_y = float(step["x"]), float(step["y"])
                reversed_ = bool(step.get("reversed", False))

                head = _turn_toward(moves, x, y, target_x, target_y, head,
                                    reversed_)

                distance = math.hypot(target_x - x, target_y - y)
                sign = -1 if reversed_ else 1

                _emit_leg(moves, diagnostics, step, index, distance, sign,
                         head, leg_speed)

                x, y = target_x, target_y

            elif kind == "toPose":
                target_x, target_y = float(step["x"]), float(step["y"])
                final_head = normalize_degres(float(step.get("head", 0)))
                reversed_ = bool(step.get("reversed", False))

                head = _turn_toward(moves, x, y, target_x, target_y, head,
                                    reversed_)

                distance = math.hypot(target_x - x, target_y - y)
                sign = -1 if reversed_ else 1

                _emit_leg(moves, diagnostics, step, index, distance, sign,
                         head, leg_speed)

                x, y = target_x, target_y

                # poseSegment.py's own final AngularSegment never receives
                # 'reversed' either -- it only shifted the *facing* turn
                # above, via +180 on the target -- so this last turn is
                # always the shortest way round, whatever 'reversed' was
                by = find_shortest_path(final_head, head)
                target = normalize_degres(head + by)

                if abs(by) > HEADING_EPSILON_DEG:
                    moves.turn_to(target, by)

                head = target

            else:
                diagnostics.append(Diagnostic.error(
                    "'{0}' is not something the robot knows how to do".format(kind),
                    step = index,
                    suggestion = "use one of: {0}".format(", ".join(STEP_TYPES))
                ).as_dict())

        except (KeyError, TypeError, ValueError) as problem:
            diagnostics.append(Diagnostic.error(
                "this step is missing something, or has the wrong kind of "
                "value: {0}".format(problem),
                step = index).as_dict())

    # nothing else in the program would hand the robot's own speed back
    # after a run that ends on a limited step
    moves.speed(normal_speed)
    moves.turn_rate(normal_turn_rate)

    ok = not any(problem["level"] == Diagnostic.ERROR for problem in diagnostics)

    return {"ok": ok,
            "moves": moves.list,
            "diagnostics": diagnostics,
            "end_pose": {"x": x, "y": y, "head": head}}


class _Moves:
    """Accumulates the flat move list, and decides `then` for each straight.

    A straight gets then = "none" when it flows directly out of the one
    before it -- the same heading, the same direction of travel -- so the
    two read as one continuous roll to the hub, exactly as the planner's own
    LinearSegment merging already treats them (trajectoryBuilder.py's
    __is_eligible_to_combine_linear). Anything else -- a turn, a wait, an arm
    call, or the end of the run -- gets "stop", because the planned
    trajectory itself comes to rest there too. An action or a settings()
    change between two straights does not break that continuity; only a real
    turn, wait or arm call does.

    It also keeps track of the DriveBase's straight speed, starting from the
    robot's own (where core.configure leaves it), so a settings() call is only
    ever written where the speed actually changes -- see speed().
    """

    def __init__(self, normal_speed_mm_s: float,
                 normal_turn_rate_deg_s: float = DEFAULT_TURN_RATE_DEG_S):
        self.list = []
        self._speed_mm_s = normal_speed_mm_s

        # the DriveBase's turn_rate right now, and the robot's own -- the one
        # every turn without a limit of its own goes back to (turn_rate())
        self._turn_rate_deg_s = normal_turn_rate_deg_s
        self._normal_turn_rate_deg_s = normal_turn_rate_deg_s

        # the most recently appended straight move, and the heading/sign it
        # travelled at, so the next one can tell whether it flows out of it.
        # None once something has stopped the robot.
        self._open_move = None
        self._open_heading = None
        self._open_sign = None

    def straight(self, mm: float, heading_deg: float):
        if abs(mm) < MM_EPSILON:
            return

        sign = 1 if mm > 0 else -1

        if (self._open_move is not None and self._open_sign == sign
                and _headings_match(self._open_heading, heading_deg)):
            self._open_move["then"] = "none"

        move = {"op": "straight", "mm": round(mm, 3), "then": "stop"}
        self.list.append(move)

        self._open_move = move
        self._open_heading = heading_deg
        self._open_sign = sign

    def turn_to(self, deg: float, by: float, pivot: str = "center",
                rate_deg_s: float | None = None):
        """rate_deg_s is a turn step's own speed, or None for the robot's.
        It is set *every* turn, not just the limited ones: the hub keeps a
        turn_rate until told otherwise, and toPoint/toPose turn as well, so
        without this a limited turn would slow every turn after it.

        pivot is what the robot turns around -- "center" spins in place,
        "left"/"right" holds that wheel still (angularSegment.py). It is only
        written into the move when it is not "center", so every run without
        a pivot compiles exactly as it did before pivots existed.

        deg is the absolute heading to turn to; by is the signed amount
        the library itself plans to turn -- shortest path normally, the long
        way round when a `turn` step's own `reversed` asks angularSegment.py
        for find_longest_path instead. The two can name the same "deg" while
        meaning very different sweeps of the mat, which is exactly why both
        ride along rather than just the target (see the module docstring)."""
        self.turn_rate(self._normal_turn_rate_deg_s if rate_deg_s is None
                       else rate_deg_s)

        move = {"op": "turn_to", "deg": round(deg, 4), "by": round(by, 4)}

        if pivot != "center":
            move["pivot"] = pivot

        self.list.append(move)
        self.stop()

    def wait(self, ms: float):
        if ms > MS_EPSILON:
            self.list.append({"op": "wait", "ms": int(round(ms))})

    def action(self, description: dict):
        self.list.append({"op": "action",
                          "id": description.get("id"),
                          "do": description.get("do"),
                          "label": description.get("label")})

    def arm(self, command: dict):
        self.list.append(dict(command, op = "arm"))
        self.stop()

    def speed(self, straight_speed_mm_s: float):
        """Drive the straights from here on at this speed -- step 6.1.

        A DriveBase keeps a settings() speed until the next one, so a limit
        on a step is just "this speed before its straight", and the next
        step that drives at the robot's own speed is what ends it. Writing
        it only on a change is what keeps two limited steps in a row from
        restoring and re-slowing between them, and an unlimited run from
        carrying any settings() call at all."""
        if abs(straight_speed_mm_s - self._speed_mm_s) < MM_EPSILON:
            return

        self.list.append({"op": "settings",
                          "straight_speed": round(straight_speed_mm_s, 3)})
        self._speed_mm_s = straight_speed_mm_s

    def turn_rate(self, deg_s: float):
        """Turn at this many degrees per second from here on -- the turn
        step's own limit, written the way speed() writes a straight's: only
        where it changes. A settings() move does not stop the robot."""
        if abs(deg_s - self._turn_rate_deg_s) < HEADING_EPSILON_DEG:
            return

        self.list.append({"op": "settings", "turn_rate": round(deg_s, 3)})
        self._turn_rate_deg_s = deg_s

    def stop(self):
        """The robot has genuinely come to rest -- a turn, a wait, or an arm
        call -- so whatever straight comes next cannot flow out of the last
        one, whatever heading and direction it happens to share with it."""
        self._open_move = None
        self._open_heading = None
        self._open_sign = None


def _headings_match(a: float, b: float, eps: float = HEADING_EPSILON_DEG) -> bool:
    diff = abs(normalize_degres(a - b))
    return diff <= eps or diff >= 360 - eps


def _normal_turn_rate_deg_s(description) -> float:
    """See DEFAULT_TURN_RATE_DEG_S for which runs fall back to it."""
    if isinstance(description, dict):
        drive_base = description.get("driveBase")

        if isinstance(drive_base, dict):
            try:
                return float(drive_base["turn_rate"])
            except (KeyError, TypeError, ValueError):
                pass

    return DEFAULT_TURN_RATE_DEG_S


def _normal_straight_speed_mm_s(description) -> float:
    """See DEFAULT_STRAIGHT_SPEED_MM_S for which runs fall back to it."""
    if isinstance(description, dict):
        drive_base = description.get("driveBase")

        if isinstance(drive_base, dict):
            try:
                return float(drive_base["straight_speed"])
            except (KeyError, TypeError, ValueError):
                pass

    return DEFAULT_STRAIGHT_SPEED_MM_S


def _pivot_straight_speed_mm_s(rate_deg_s, normal_rate_deg_s: float,
                               normal_speed_mm_s: float,
                               track_width_cm: float) -> float:
    """The straight_speed a pivot needs the DriveBase to be set to.

    The hub drives a pivot as an arc(), which is held to straight_speed as
    well as turn_rate: the middle of the axle really does travel, half a
    track width from the held wheel. So a pivot faster than normal needs both
    raised. Any other pivot wants the robot's own speed, not whatever the
    drive before it happened to leave behind.
    """
    if rate_deg_s is None or rate_deg_s <= normal_rate_deg_s:
        return normal_speed_mm_s

    return max(normal_speed_mm_s,
               math.radians(rate_deg_s) * track_width_cm * 10 / 2)


def _pivot_track_width(description, diagnostics: list, index: int) -> float:
    """The planner's track width, in cm, for working out where a pivot ends.

    The hub swings the robot around half the DriveBase's own axle track
    instead, so where the run's robot carries both and they disagree, the
    robot will not end up where the plan says -- worth a warning, once.
    """
    track_width_cm = robot_from_description(description).kinematics.track_width

    drive_base = (description.get("driveBase")
                  if isinstance(description, dict) else None)

    try:
        axle_track_mm = float(drive_base["axle_track_mm"])
    except (KeyError, TypeError, ValueError):
        return track_width_cm

    if abs(axle_track_mm - track_width_cm * 10) > PIVOT_TRACK_MISMATCH_MM:
        diagnostics.append(Diagnostic.warning(
            "the robot's track width ({0} cm) and its DriveBase axle track "
            "({1} mm) disagree, so a pivot will not end where it is drawn"
                .format(_plain(track_width_cm), _plain(axle_track_mm)),
            step = index,
            suggestion = "measure the distance between the wheels and use it "
                         "for both").as_dict())

    return track_width_cm


def _plain(value: float):
    value = round(value, 2)
    return int(value) if value == int(value) else value


def _pivot_end(x: float, y: float, head: float, target: float, pivot: str,
               track_width_cm: float):
    """Where the middle of the axle ends up after pivoting from `head` to
    `target` around the held wheel -- AngularSegment's own formula
    (angularSegment.py, motion_from_profile_state). It depends only on the
    two headings, not on which way round or how many times the robot went."""
    side = 1 if pivot == "right" else -1
    r = track_width_cm / 2

    h0, h = math.radians(head), math.radians(target)

    return (x + side * r * (-math.sin(h0) + math.sin(h)),
            y + side * r * (math.cos(h0) - math.cos(h)))


def _tangent_face(x: float, y: float, target_x: float, target_y: float,
                  current_head: float) -> float:
    """The heading a straight line from here to the target points along --
    pointSegment.py's own `head = atan2(dy, dx)`, the same tangent a tank
    drive is always forced onto (docs/web-planner.md, step 1.1). If the two
    points coincide there is no line to point along, so the robot keeps
    whatever heading it already has, the same as an untouched AngularSegment
    would."""
    dx, dy = target_x - x, target_y - y

    if abs(dx) < 1e-9 and abs(dy) < 1e-9:
        return current_head

    return normalize_degres(math.degrees(math.atan2(dy, dx)))


def _turn_toward(moves: _Moves, x: float, y: float, target_x: float,
                 target_y: float, head: float, reversed_: bool) -> float:
    """toPoint/toPose's first turn: face the target, or its mirror image if
    driving there backwards -- pointSegment.py's own `head = tangent; if
    reversed: head = 180 + head`. Returns the heading afterwards, whether or
    not a turn_to move was actually needed to reach it.

    Always the shortest way round, never the long way -- unlike a plain
    `turn` step, pointSegment.py/poseSegment.py never pass their own
    `reversed` on to the AngularSegment that does this turning
    (`AngularSegment(None, None, kinematics, head)`, no fifth argument), so
    there is no find_longest_path branch to reach here. 'reversed' already
    did its only job by shifting `face` 180 degrees above.
    """
    face = _tangent_face(x, y, target_x, target_y, head)

    if reversed_:
        face = normalize_degres(180 + face)

    by = find_shortest_path(face, head)
    target = normalize_degres(head + by)

    if abs(by) > HEADING_EPSILON_DEG:
        moves.turn_to(target, by)

    return target


def _reject_actions(diagnostics: list, step: dict, index: int):
    """A wait step has no distance to place an action against, and step 5.2
    took time off the table -- so a wait simply cannot carry one any more.
    canCarryActions in runEditor.ts never offers "+ action while driving" on
    a wait, so this only ever fires for a hand-edited or pre-5.2 saved run --
    see _emit_wait, and compile_drive_program's own note above."""
    if step.get("actions"):
        diagnostics.append(Diagnostic.error(
            "an action cannot be attached to a wait step",
            step = index,
            suggestion = "attach it to the step before or after instead"
        ).as_dict())


def _emit_leg(moves: _Moves, diagnostics: list, step: dict, index: int,
             leg_len_cm: float, sign: int, heading_deg: float,
             straight_speed_mm_s: float):
    """One straight leg -- a whole `drive` step, or the straight part of a
    `toPoint`/`toPose` -- at straight_speed_mm_s, split at every action
    that falls on it.

    straight_speed_mm_s is the step's own speed limit, or the robot's own
    speed when it has none (step 6.1): a limit covers the whole leg, so it
    never splits it -- before 6.1 a limit's from/to did, and a limit placed
    a sliver into the leg wrote a straight(0) between two settings() calls.

    leg_len_cm is always positive, and is what a negative "cm" ("from the
    end") resolves against -- the same rule _at_within_step applies in
    headless.py, simplified because a leg here has no merged builder segment
    to worry about: this walks the description directly, one leg at a time,
    rather than through TrajectoryBuilder's own combined profiles. Actions on
    toPoint/toPose measure "cm" along this same straight part, which is why
    they can share this one function with a plain drive.
    """
    moves.speed(straight_speed_mm_s)

    cuts = []   # (position_cm, order, action); order breaks ties

    for order, action in enumerate(step.get("actions", [])):
        at = action.get("at") or {}

        if "ms" in at:
            diagnostics.append(Diagnostic.error(
                "an action placed in time on a moving step is not "
                "supported here",
                step = index,
                suggestion = "give it a distance into the step instead"
            ).as_dict())
            continue

        if "cm" not in at:
            diagnostics.append(Diagnostic.error(
                "an action does not say when it should happen",
                step = index).as_dict())
            continue

        value = float(at["cm"])
        position = leg_len_cm + value if value < 0 else value

        if position < -CM_EPSILON or position > leg_len_cm + CM_EPSILON:
            diagnostics.append(Diagnostic.warning(
                "an action {0}cm into this step was dropped, because the "
                "step only goes as far as {1}cm"
                .format(round(value, 2), round(leg_len_cm, 2)),
                step = index,
                suggestion = "put it before {0}cm, or make the step longer"
                             .format(round(leg_len_cm, 2))).as_dict())
            continue

        cuts.append((min(max(position, 0.0), leg_len_cm), order, action))

    cuts.sort(key = lambda cut: (cut[0], cut[1]))

    cursor = 0.0

    for position, _order, action in cuts:
        moves.straight((position - cursor) * sign * 10, heading_deg)
        cursor = position
        moves.action(action)

    moves.straight((leg_len_cm - cursor) * sign * 10, heading_deg)


def _emit_wait(moves: _Moves, ms_len: int):
    """A plain wait: the robot sits still for ms_len. Used to split around
    every action on the step -- wait(a), action, wait(b) -- but step 5.2
    also removed the only placement a wait step's own action could ever
    use ("ms"), and canCarryActions in runEditor.ts never let the editor
    attach one in the first place; see _reject_actions, called by this
    step's own caller before this function runs. Nothing left to split
    around, so this is just the one call."""
    moves.wait(ms_len)

    if ms_len > 0:
        moves.stop()


def _process_turn_actions(moves: _Moves, diagnostics: list, step: dict, index: int):
    """A turn covers no distance, so the only moment an action on one can
    mean is its very start, before any turning happens -- cm: 0. Anything
    else is a step ahead of itself, and gets a warning rather than being
    silently moved -- the same rule step 5.2 now applies in headless.py too
    (see _warn_if_turn_action_off_start there).
    """
    for action in step.get("actions", []):
        at = action.get("at") or {}

        if "ms" in at:
            diagnostics.append(Diagnostic.error(
                "an action placed in time is not supported here",
                step = index,
                suggestion = "give it a distance into the step instead"
            ).as_dict())
            continue

        if "cm" not in at:
            diagnostics.append(Diagnostic.error(
                "an action does not say when it should happen",
                step = index).as_dict())
            continue

        if abs(float(at["cm"])) > CM_EPSILON:
            diagnostics.append(Diagnostic.warning(
                "an action on a turn only ever fires at its start",
                step = index,
                suggestion = "move it to the next step").as_dict())

        moves.action(action)


def _emit_arm(moves: _Moves, diagnostics: list, step: dict, index: int):
    """An arm step: the robot is already stopped, and the motor's own call
    blocks (wait=True) for as long as it takes -- see docs/web-planner.md's
    "why dropping timed triggers matters". The wait segment and the implicit
    marker the old recorded format needed for this are both gone: step 5.2's
    own note already called that marker "internal ... and goes away in 5.4
    anyway", and there is nothing left here for a marker to be relative to.

    An armStep's "actions" list only ever held that implicit marker (an
    id and nothing else) -- but if it carries an explicit "do", that is a
    deliberate override of the step's own motor call (the same precedence
    _arm_command's caller in headless.py gives it), kept here for whoever
    relies on it. More than one action, or one with its own "at", cannot be
    placed against a single blocking call, and is reported rather than
    guessed at.
    """
    explicit = step.get("actions", [])
    command = _arm_command(step)
    label = step.get("label")

    if explicit:
        first = explicit[0]

        if first.get("do") is not None:
            override = dict(first["do"])

            if "code" not in override:
                override["wait"] = True

            command = override

        label = first.get("label") or label

        if len(explicit) > 1 or first.get("at") is not None:
            diagnostics.append(Diagnostic.warning(
                "an arm step only ever does the one thing it already "
                "implies -- anything else attached to it is ignored",
                step = index).as_dict())

    moves.arm(dict(command, label = label))
