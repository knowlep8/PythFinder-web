"""Build a run from a plain description, with no interface anywhere.

This is the door the web planner knocks on. It takes the run as JSON-shaped
data -- the same shape the browser saves and reloads -- and hands back
everything needed to draw it, complain about it, and download it:

    {
      "ok": True,
      "total_ms": 15641,
      "poses": [ {"t": 0, "x": -46.0, "y": -83.0, "head": 0.0}, ... ],
      "markers": [ {"id": "a1", "step": 0, "time_ms": 1764}, ... ],
      "diagnostics": [ {"level": "warning", "message": ..., "step": 1, ...} ],
      "module_text": "<the .py file to save and upload to the hub>",
      "builder_source": "<the equivalent TrajectoryBuilder chain, for the desktop tool>"
    }

Nothing here raises for a badly described run: a run a child typed wrong is
ordinary, not exceptional, so problems come back as diagnostics next to the
step that caused them.

Step 5.7: "module_text" is the DriveBase file (driveModule.py, steps 5.4/5.5)
-- straight(), turn_to(), wait() and the run's own actions, a few hundred
bytes of readable Python -- not the older recording of wheel powers every few
milliseconds (hubModule.py). That format stays in the library for a run
already on the hub; this function just stops handing it out. A diagnostic
that belongs to the run as a whole rather than any one step (today, only "no
DriveBase numbers of its own") is folded into "diagnostics" above with
step: None; see build_run's own body for why a *step*-specific one from the
move-list compiler is not folded in the same way.

The run description looks like this:

    {
      "version": 2,
      "name": "run_a",
      "steps_ms": 6,
      "robot": "fll_team",
      "start": {"x": -46, "y": -83, "head": 0},
      "steps": [
        {"type": "drive", "cm": 75,
         "actions": [{"id": "a1", "at": {"cm": 35}, "label": "arm down"}]},
        {"type": "wait", "ms": 600},
        {"type": "turn", "deg": 90},
        {"type": "toPose", "x": -46, "y": -83, "head": 0}
      ]
    }

"robot" is "fll_team", a bare object of planning numbers (the pre-5.3 shape),
or a named profile with its planning numbers nested under "planning" and a
"driveBase" alongside them -- see robot_from_description. "start" may carry a
"name" too, step 5.3's own addition; neither this function nor anything below
reads it, since it exists only for the browser's own pickers.

See docs/web-planner.md, steps 1.7 and 5.3.
"""

import math

from pythfinder.Components.BetterClasses.mathEx import Point, Pose
from pythfinder.Trajectory.Kinematics.TankKinematics import TankKinematics
from pythfinder.Trajectory.constraints import Constraints, Constraints2D
from pythfinder.Trajectory.diagnostics import Diagnostic
from pythfinder.Trajectory.robotConfig import FLL_ROBOT, RobotConfig
from pythfinder.Trajectory.trajectoryBuilder import TrajectoryBuilder


VERSION = 2

# how often a pose is kept for drawing. The states are one per millisecond,
# which is far more than a path on a screen can show.
DEFAULT_POSE_EVERY_MS = 20

STEP_TYPES = ("drive", "wait", "turn", "toPoint", "toPose", "armStep")

# the steps with a straight part, so the only ones a speed limit can slow
DRIVING_STEPS = ("drive", "toPoint", "toPose")

# A sequential arm step is given at least this long, so that a small sweep
# still reads as a step of its own on the timeline.
LEAST_ARM_MS = 150

# Below this many cm, a turn action's own placement is the same as cm: 0 --
# nothing a person typed on purpose, only float error left by AngularSegment.
TURN_ACTION_CM_EPSILON = 1e-6


def arm_step_ms(step: dict) -> int:
    """How long an arm step is expected to take, in milliseconds.

    From the motor's own terms: turning `angle` degrees at `speed` degrees per
    second takes angle/speed seconds. It is an estimate and nothing more -- the
    robot waits for the motor itself, not for this number -- but the run length
    on screen is built from it, so it should not be silly.

    `run_until_stalled` has no angle to work from, so it gets a plain guess.
    """
    speed = abs(float(step.get("speed", 0))) or 1

    if step.get("call") == "run_until_stalled":
        return int(step.get("expected_ms", 1000))

    angle = abs(float(step.get("angle", 0)))

    return max(LEAST_ARM_MS, int(angle / speed * 1000))


def robot_from_description(description) -> RobotConfig:
    """The robot to plan for: the team's, or one described by its numbers.

    Step 5.3 adds a third shape: a named profile, with its planning numbers
    nested under "planning" and a "driveBase" alongside them --

        {"name": "Team robot",
         "planning": {"track_width_cm": 16, "max_velocity_cm_s": 64.3, ...},
         "driveBase": {"wheel_diameter_mm": 56, ...}}

    "driveBase" is what the hub drives with, so a robot that has one is
    planned at its speeds and accelerations (step 6.7, _drive_base_limits);
    one without is planned at the library's own. `description.get("planning", description)` is what makes the old,
    flat shape and the new, nested one both work with the same code below --
    a run without a "planning" key is the pre-5.3 shape, and its own numbers
    sit where "planning"'s would otherwise be.
    """
    if description is None or description == "fll_team":
        return FLL_ROBOT.copy()

    if isinstance(description, str):
        raise ValueError("unknown robot '{0}'".format(description))

    numbers = description.get("planning", description)

    track_width = float(numbers["track_width_cm"])
    offset = float(numbers.get("center_offset_cm", 0))

    top_speed = float(numbers["max_velocity_cm_s"])
    drive_base = description.get("driveBase")

    return RobotConfig(
        kinematics = TankKinematics(track_width, center_offset = Point(offset, 0)),
        constraints = (_drive_base_limits(drive_base, track_width, top_speed)
                       if isinstance(drive_base, dict) else
                       Constraints2D(track_width = track_width)),
        real_max_velocity = top_speed,
        max_power = float(numbers.get("max_power", 100)),
        width_cm = float(numbers.get("width_cm", 0)),
        length_cm = float(numbers.get("length_cm", 0)))


def _drive_base_limits(drive_base: dict, track_width: float,
                       top_speed: float) -> Constraints2D:
    """The planner's limits, from the DriveBase numbers the hub is given.

    A number the profile lacks keeps the library's default. No speed is
    planned past what the wheels can really do.
    """
    limits = Constraints2D(track_width = track_width)

    def number(key, default):
        value = float(drive_base.get(key, default))

        if not math.isfinite(value) or value <= 0:
            raise ValueError("its {0} has to be above 0".format(
                key.replace("_", " ")))

        return value

    # 20 cm/s and 150 °/s are DEFAULT_STRAIGHT_SPEED_MM_S and
    # DEFAULT_TURN_RATE_DEG_S in driveProgram.py, which cannot be imported here
    speed = number("straight_speed", 200) / 10
    acceleration = number("straight_acceleration", limits.linear.ACC * 10) / 10
    rate = math.radians(number("turn_rate", 150))
    turn_acceleration = math.radians(
        number("turn_acceleration", math.degrees(limits.angular.ACC)))

    # the middle of the axle is this far from the held wheel of a pivot
    radius = track_width / 2

    if top_speed > 0:
        speed = min(speed, top_speed)

    # The hub drives a pivot as an arc(), held to both its straight and its
    # turn settings, whichever is slower.
    pivot_rate = min(rate, speed / radius)

    if top_speed > 0:
        rate = min(rate, top_speed / radius)
        pivot_rate = min(pivot_rate, top_speed / track_width)

    pivot_acceleration = min(turn_acceleration, acceleration / radius)

    limits.linear = Constraints(speed, acceleration, acceleration)
    limits.angular = Constraints(rate, turn_acceleration, turn_acceleration)
    limits.pivot = Constraints(pivot_rate, pivot_acceleration, pivot_acceleration)

    return limits


def pose_from_description(description) -> Pose:
    if description is None:
        return Pose()

    return Pose(x = float(description.get("x", 0)),
                y = float(description.get("y", 0)),
                head = float(description.get("head", 0)))


def build_run(run: dict, pose_every_ms: int = DEFAULT_POSE_EVERY_MS) -> dict:
    """Turn a described run into something to draw, check and download."""
    # Imported here, not at module level: driveProgram.py imports STEP_TYPES,
    # _arm_command and pose_from_description back out of *this* module, so an
    # import at the top would be a cycle that fails while headless.py is
    # still executing its own top-level statements. By the time build_run is
    # actually called, headless.py has finished loading and the cycle
    # resolves fine.
    from pythfinder.Export.driveModule import drive_module_text
    from pythfinder.Export.driveProgram import (_normal_straight_speed_mm_s,
                                                 _normal_turn_rate_deg_s)

    diagnostics = []

    name = run.get("name", "trajectory")
    steps_ms = int(run.get("steps_ms", 6))
    steps = run.get("steps", [])

    try:
        robot = robot_from_description(run.get("robot"))
    except (ValueError, KeyError, TypeError) as problem:
        diagnostics.append(Diagnostic.error(
            "this robot cannot be used: {0}".format(problem),
            suggestion = "check the robot settings"))

        return _nothing_to_drive(name, diagnostics)

    builder = TrajectoryBuilder(pose_from_description(run.get("start")),
                                robot = robot)
    builder.print_diagnostics = False

    # which described step each builder segment came from. They can differ:
    # consecutive drives in the same direction, and consecutive waits, are
    # merged into one segment, so a later step may add to an earlier segment.
    segment_owner = []
    action_steps = {}

    # How far into the current run of merged steps we are: milliseconds for
    # waits, centimetres for drives.
    #
    # Merging is right for the motion and wrong for what is attached to it.
    # Consecutive waits become one segment, and arm steps are waits, so two arm
    # steps in a row share one; consecutive drives in the same direction become
    # a single acceleration profile. A marker is placed relative to the
    # *segment*, which belongs to whichever step created it -- so without these,
    # "at the start of this step" means the start of the step before it.
    #
    # Left uncorrected it is the worse kind of wrong. Both arm steps fire on the
    # same millisecond, the arm told to do two things at once. An action on the
    # second of two drives fires up to three seconds early, with no diagnostic
    # at all: the file downloads, looks right, and moves the arm confidently at
    # the wrong place on the mat.
    into_wait = 0
    into_line = 0.0

    # Step 4.5: whether the chain needs to say Constraints/Constraints2D are
    # not among fll_run_template.py's own imports -- only worth the note when
    # a speed limit actually placed one.
    used_speed_limits = False

    # Step 6.1: the speed limit the builder is currently planning at, in
    # cm/s, or None for the robot's own. A constraint lasts until the next
    # one (see _speed_limit_line), so only a step that wants a *different*
    # speed from the one before it places a marker -- two limited steps in a
    # row do not restore and re-slow between them.
    planned_limit = None
    normal_speed_mm_s = _normal_straight_speed_mm_s(run.get("robot"))
    normal_turn_rate = _normal_turn_rate_deg_s(run.get("robot"))

    # step 6.7: planned at a DriveBase's numbers, not the library's defaults
    own_limits = robot.constraints.pivot is not None

    # Step 3.4's desktop-tool view, one entry per described step: its own
    # .method(...) line, then one further-indented marker line per action.
    # Built in this same loop rather than a second pass over `steps`, so it
    # can only ever place a marker exactly where _add_action just did -- the
    # `at` computed a line below is the one both of them use.
    chain_blocks = []

    # The simulator's preset plans at the library's defaults, so the chain has
    # to say this robot's own limits before anything moves. They ride on a 1ms
    # wait because a marker on a real first step can come too late: 0cm into a
    # turn is its end, and toPoint/toPose keep their opening turn as built.
    if own_limits and steps:
        chain_blocks.append([
            ".wait(1)   # this robot's own speeds, for everything after",
            "    " + _speed_limit_line(0, None, robot.constraints)])
        used_speed_limits = True

    for index, step in enumerate(steps):
        kind = step.get("type")

        if kind not in ("wait", "armStep"):
            into_wait = 0

        if kind != "drive":
            into_line = 0.0

        # A turn's own speed is settled before the step is added, because the
        # builder takes it as part of the turn rather than as a marker.
        rate_deg_s, problem = turn_rate_of(step, index)

        if problem is not None:
            diagnostics.append(problem)

        rate_deg_s, problem = cap_at_top_speed(
            rate_deg_s, top_turn_rate_deg_s(run.get("robot"), step.get("pivot")),
            "°/s", index)

        if problem is not None:
            diagnostics.append(problem)

        planned_step = step

        if rate_deg_s is not None:
            planned_step = dict(step, turnRate_deg_s = _planned_speed(
                rate_deg_s, normal_turn_rate,
                math.degrees(robot.constraints.angular.MAX_VEL)))

        _add_step(builder, planned_step, index, diagnostics)

        while len(segment_owner) < len(builder.segments):
            segment_owner.append(index)

            # a new segment: this step begins it, so offsets start again
            into_wait = 0
            into_line = 0.0

        block = [_chain_step_line(planned_step)]

        for action in step.get("actions", []):
            _check_code(action, index, diagnostics)

            raw_at = action.get("at")

            if _placed_by_time(raw_at):
                diagnostics.append(Diagnostic.error(
                    "an action can only be placed by distance now, not a time",
                    step = index,
                    suggestion = "give it a distance into the step instead"))
                continue

            if kind == "turn":
                _warn_if_turn_action_off_start(raw_at, index, diagnostics)

            at = _at_within_step(raw_at, step, into_wait, into_line)

            if _add_action(builder, dict(action, at = at), index, diagnostics):
                action_steps[action.get("id")] = index

            marker_line = _chain_marker_line(action, at)

            if marker_line is not None:
                block.append("    " + marker_line)

        limit_cm_s, problem = speed_limit_of(step, index)

        if problem is not None:
            diagnostics.append(problem)

        limit_cm_s, problem = cap_at_top_speed(
            limit_cm_s, top_speed_cm_s(run.get("robot")), "cm/s", index)

        if problem is not None:
            diagnostics.append(problem)

        if kind in DRIVING_STEPS and limit_cm_s != planned_limit:
            start = _at_within_step({"cm": 0}, step, into_wait, into_line)
            constraints = robot.constraints.copy()
            planned_vel = None

            if limit_cm_s is not None:
                planned_vel = _planned_speed(limit_cm_s, normal_speed_mm_s / 10,
                                             robot.constraints.linear.MAX_VEL)
                constraints.linear.set(vel = planned_vel)

            builder.addRelativeDisplacementConstraints(start["cm"], constraints)
            block.append("    " + _speed_limit_line(
                start["cm"], planned_vel, constraints if own_limits else None))

            planned_limit = limit_cm_s
            used_speed_limits = True

        chain_blocks.append(block)

        into_wait += _step_own_ms(step)
        into_line += _step_own_cm(step)

    builder_source = _builder_chain_text(run.get("start") or {}, chain_blocks,
                                         used_speed_limits)

    trajectory = builder.build()

    for problem in trajectory.diagnostics:
        problem.step = _described_step(problem.step, segment_owner)
        diagnostics.append(problem)

    ok = not any(problem.is_error() for problem in diagnostics)

    # Step 5.7: the file to hand over is no longer this trajectory's own
    # recorded-powers rendering (hubModule.py) -- it is the DriveBase move
    # list compiled straight from the run description (driveProgram.py /
    # driveModule.py, steps 5.4/5.5). hubModule.py and the hub's recorded
    # trajectory.py both stay in the library -- a run already on the hub can
    # still import Trajectory, and step 5.8 decides whether that ever goes
    # away -- this function just stops handing that format out.
    drive_result = drive_module_text(run)

    if ok and not drive_result["ok"]:
        # A shape the loop above thought was fine, but the drive compiler
        # alone refuses. Rare -- step 5.2 unified the placement rules the two
        # enforce -- but a hand-edited or pre-5.2 saved run can still reach
        # one, and every diagnostic here is genuinely new, so all of them are
        # kept, against whichever step compile_drive_program itself named.
        new_diagnostics = drive_result["diagnostics"]
    else:
        # Otherwise, fold in only the run-wide ones -- there is only one
        # today, "no DriveBase numbers of its own". A *step*-specific one
        # here would very likely just be the loop above's own problem
        # again, in different words and quite possibly against a different
        # step number: compile_drive_program does not know which steps
        # TrajectoryBuilder merged into one acceleration profile, so it
        # checks each described step's own placement on its own, not the
        # merged segment's -- see docs/web-planner.md, step 5.4. Showing
        # both would tell a team member the same mistake twice, worded two
        # different ways, on two different steps.
        new_diagnostics = [raw for raw in drive_result["diagnostics"]
                           if raw["step"] is None]

    for raw in new_diagnostics:
        diagnostics.append(Diagnostic(level = raw["level"], message = raw["message"],
                                      step = raw["step"], suggestion = raw["suggestion"],
                                      time_ms = raw["time_ms"]))

    ok = ok and drive_result["ok"]
    module_text = drive_result["module_text"] if drive_result["ok"] else None

    return {"version": VERSION,
            "name": name,
            "ok": ok,
            "total_ms": trajectory.TIME,
            "steps": _step_times(builder, segment_owner, steps),
            "poses": _poses(trajectory, pose_every_ms),
            # already in the order they fire, which is the order the hub
            # expects the actions to be bound in
            "markers": [{"id": marker.function,
                         "step": action_steps.get(marker.function),
                         "time_ms": marker.time}
                        for marker in trajectory.MARKERS],
            "diagnostics": [problem.as_dict() for problem in diagnostics],
            # the DriveBase file to save -- see the note above
            "module_text": module_text,
            # step 3.4: the equivalent TrajectoryBuilder chain, for the
            # desktop tool's own simulator -- read-only, not needed to drive
            # the robot
            "builder_source": builder_source}


def _step_own_ms(step: dict) -> int:
    """How much time this step adds to a run of merged waits. 0 if it is not one."""
    kind = step.get("type")

    if kind == "armStep":
        return arm_step_ms(step)

    if kind == "wait":
        try:
            return int(step["ms"])
        except (KeyError, TypeError, ValueError):
            return 0

    return 0


def _step_own_cm(step: dict) -> float:
    """How much distance this step adds to a merged drive. 0 if it is not one.

    Always positive: displacement along the path grows whichever way the robot
    faces, and a reversed drive starts a new segment anyway -- the builder only
    combines drives whose signs match.
    """
    if step.get("type") != "drive":
        return 0.0

    try:
        return abs(float(step["cm"]))
    except (KeyError, TypeError, ValueError):
        return 0.0


def _placed_by_time(at) -> bool:
    """True for a raw, person-written (or old-saved-run) `at` using "ms".

    Step 5.2: timed triggers are gone from the run format -- an action split
    a drive for the DriveBase (5.4/5.5), and a DriveBase has no notion of "so
    many milliseconds in". Checked against the *raw* value a caller was
    handed, before _at_within_step has a chance to synthesise its own
    internal "ms" (the armStep's implicit marker, a turn's own start) --
    those are never what this is guarding against.
    """
    return isinstance(at, dict) and "ms" in at


def _warn_if_turn_action_off_start(at, index: int, diagnostics: list):
    """A turn covers no distance, so cm: 0 is the only value that means
    anything -- anything else is a step ahead of itself. Still placed (at
    the turn's own start, by _at_within_step), just with a warning rather
    than a silent surprise: see driveProgram.py's _process_turn_actions,
    which reaches the identical rule from the flat move list's own side.
    """
    if not isinstance(at, dict) or "cm" not in at:
        return

    try:
        off_start = abs(float(at["cm"])) > TURN_ACTION_CM_EPSILON
    except (TypeError, ValueError):
        return

    if off_start:
        diagnostics.append(Diagnostic.warning(
            "an action on a turn only ever fires at its start",
            step = index,
            suggestion = "move it to the next step"))


def _at_within_step(at, step: dict, into_wait: int, into_line: float):
    """Move an action's placement from "into this step" to "into this segment".

    Steps merge; markers do not know it. Everything here is the difference
    between the two, and it applies to every action alike -- an earlier version
    offset only the arm step's own implicit marker, which left an explicit one
    on the same step firing inside the step before it.

    A negative value counts back from the end of *this* step, not the merged
    segment's, so it is resolved here against the step's own length rather than
    left to the builder, which knows only the segment.

    Step 5.2 removed `ms` placement from what a person can type -- every
    caller now rejects a raw `at` containing "ms" before this function ever
    sees it. Only two internal uses of "ms" survive, both synthesised here,
    never supplied: the armStep's own implicit marker below, and a turn's
    "cm" action, converted to "ms" because a turn's own *displacement* is a
    razor-thin float sliver an AngularSegment leaves behind (see
    _warn_if_turn_action_off_start) where its *elapsed time* is not.
    """
    kind = step.get("type")

    if at is None:
        if kind != "armStep":
            return at

        # its own step: the arm starts as the robot comes to rest. The +1 keeps
        # it just inside the segment, and the goldens pin these times.
        return {"ms": into_wait + 1}

    if "cm" in at and kind == "drive":
        value = float(at["cm"])
        within = _step_own_cm(step) + value if value < 0 else value

        return dict(at, cm = into_line + within)

    if "cm" in at and kind == "turn":
        # A turn covers no distance, so the only moment a distance can mean
        # is the turn's own start -- routed through the segment's elapsed
        # time, which AngularSegment tracks properly, rather than its
        # displacement, which does not (see the note above).
        return {"ms": into_wait}

    return at


def _add_step(builder: TrajectoryBuilder, step: dict, index: int, diagnostics: list):
    kind = step.get("type")

    try:
        if kind == "drive":
            builder.inLineCM(float(step["cm"]))

        elif kind == "wait":
            builder.wait(int(step["ms"]))

        elif kind == "armStep":
            # The robot stops and the arm runs to completion before the next
            # step. On the hub that waiting happens on the follow loop, which
            # discounts it -- so the length here only has to be a fair guess at
            # how long the motor takes, not a promise.
            builder.wait(arm_step_ms(step))

        elif kind == "turn":
            # a bad rate is reported by build_run's own loop, with the other
            # per-step limits; here it just turns at the robot's own rate
            rate_deg_s, _ = turn_rate_of(step, index)

            builder.turnToDeg(float(step["deg"]), bool(step.get("reversed", False)),
                              step.get("pivot"), rate_deg_s)

        elif kind == "toPoint":
            builder.toPoint(Point(float(step["x"]), float(step["y"])),
                            bool(step.get("reversed", False)))

        elif kind == "toPose":
            builder.toPose(Pose(float(step["x"]), float(step["y"]),
                                float(step.get("head", 0))),
                           bool(step.get("reversed", False)))

        else:
            diagnostics.append(Diagnostic.error(
                "'{0}' is not something the robot knows how to do".format(kind),
                step = index,
                suggestion = "use one of: {0}".format(", ".join(STEP_TYPES))))

    except (KeyError, TypeError, ValueError) as problem:
        diagnostics.append(Diagnostic.error(
            "this step is missing something, or has the wrong kind of value: {0}"
                .format(problem),
            step = index))


def _code_problems(code: str) -> list:
    """Simple, readable checks for code that would block the whole robot.

    Not real analysis -- substring checks, same as the plan asks for. A
    parallel action's code runs on the follow loop itself, which has no
    threading: anything that blocks here stalls driving, not just whatever
    the action was meant to do.
    """
    problems = []

    if "wait(" in code:
        problems.append((
            "this action's code calls wait(), which blocks the whole robot "
            "while it runs",
            "remove it, or use a sequential 'Move arm' step instead"))

    if "while" in code:
        problems.append((
            "this action's code contains a while loop, which can block the "
            "whole robot",
            "remove it, or use a sequential 'Move arm' step instead"))

    # run_angle and run_target both wait by default -- see _call_for in
    # hubModule.py, "the ones that finish". The plan names only run_angle;
    # run_target is the same class of call for the same reason.
    for call in ("run_angle(", "run_target("):
        if call in code and "wait=False" not in code:
            problems.append((
                "this action's code calls {0}() without wait=False, which "
                "blocks the whole robot".format(call[:-1]),
                "add wait=False, or use a sequential 'Move arm' step instead"))

    return problems


def _check_code(action: dict, index: int, diagnostics: list):
    """Syntax-check a custom action's code, and warn on obvious blocking.

    `compile()` only proves the code parses -- it cannot run on a hub that
    is not there, so it cannot know whether the names it calls exist, or
    what the robot actually does. A stub proves what code says, never what
    the platform has; see step 3.1 for the fuller version of this lesson.

    A blank action is not an error: it is one mid-way through being typed,
    the same allowance an unfinished arm step gets. _actions_source in
    hubModule.py turns it into a plain `pass`.
    """
    do = action.get("do")

    if not isinstance(do, dict) or "code" not in do:
        return

    code = str(do.get("code") or "")

    if not code.strip():
        return

    try:
        compile(code, "<action>", "exec")
    except SyntaxError as problem:
        diagnostics.append(Diagnostic.error(
            "this action's code will not run: {0}".format(problem.msg),
            step = index,
            suggestion = ("check the Python -- line {0}".format(problem.lineno)
                         if problem.lineno else None)))
        return   # a syntax error makes the blocking check unreliable

    for message, suggestion in _code_problems(code):
        diagnostics.append(Diagnostic.warning(message, step = index,
                                              suggestion = suggestion))


def _add_action(builder: TrajectoryBuilder, action: dict, index: int,
                diagnostics: list) -> bool:
    """Attach one action to the step just added. True if it took."""
    if not builder.segments:
        diagnostics.append(Diagnostic.warning(
            "an action was dropped, because nothing has moved yet",
            step = index,
            suggestion = "put a move or a turn before it"))
        return False

    at = action.get("at", {})

    # the action's id is handed over where a function would normally go. It is
    # never called here -- the hub binds the real motor code to it later -- but
    # it rides along on the marker, so the order markers come back in is the
    # order the actions fire.
    identifier = action.get("id")

    if "cm" in at:
        builder.addRelativeDisplacementMarker(float(at["cm"]), identifier)
    elif "ms" in at:
        builder.addRelativeTemporalMarker(int(at["ms"]), identifier)
    else:
        diagnostics.append(Diagnostic.error(
            "an action does not say when it should happen",
            step = index,
            suggestion = "give it a distance into the step, or a time"))
        return False

    return True


def _arm_command(step: dict) -> dict:
    """An arm step's motor call, in the shape the generated file needs.

    `wait` is the whole point of a sequential step: the hub blocks here until
    the motor is done, and the follow loop discounts the time.
    """
    return {"motor": step.get("motor", "leftTask"),
            "call": step.get("call", "run_angle"),
            "speed": step.get("speed", 500),
            "angle": step.get("angle"),
            "wait": True}


# Matches FINISHING_CALLS's own labels in runEditor.ts, so the wording an
# arm step shows in the browser is the wording it shows in this comment.
_ARM_CALL_WORDS = {
    "run_angle": "turn by {angle}° at {speed}°/s",
    "run_target": "turn to {angle}° at {speed}°/s",
    "run_until_stalled": "run at {speed}°/s until it stops",
}


def _chain_step_line(step: dict) -> str:
    """The .method(...) call this step becomes in the desktop-tool chain.

    Named here and nowhere else: the *values* -- offsets, which segment a
    marker lands in -- come from _at_within_step and the accumulators in
    build_run's own loop, the same ones real placement uses. This only says
    which TrajectoryBuilder method the step is.
    """
    kind = step.get("type")

    if kind == "drive":
        return ".inLineCM({0})".format(step.get("cm", 0))

    if kind == "wait":
        return ".wait({0})".format(step.get("ms", 0))

    if kind == "armStep":
        words = _ARM_CALL_WORDS.get(step.get("call", "run_angle"), "{call}").format(
            call = step.get("call", "run_angle"),
            angle = step.get("angle", 0),
            speed = step.get("speed", 500))

        # a step here, not a builder method of its own -- see _add_step
        return ".wait({0})   # {1}: {2} (estimated)".format(
            arm_step_ms(step), step.get("motor", "leftTask"), words)

    reversed_arg = ", reversed = True)" if step.get("reversed") else ")"

    if kind == "turn":
        pivot = step.get("pivot")
        pivot_arg = (", pivot = '{0}'".format(pivot)
                     if pivot not in (None, "center") else "")

        rate, problem = turn_rate_of(step, 0)
        rate_arg = (", max_rate_deg_s = {0}".format(_round_speed(rate))
                    if rate is not None and problem is None else "")

        return ".turnToDeg({0}{1}{2}{3}".format(
            step.get("deg", 0), pivot_arg, rate_arg, reversed_arg)

    if kind == "toPoint":
        return ".toPoint(Point({0}, {1}){2}".format(
            step.get("x", 0), step.get("y", 0), reversed_arg)

    if kind == "toPose":
        return ".toPose(Pose({0}, {1}, {2}){3}".format(
            step.get("x", 0), step.get("y", 0), step.get("head", 0), reversed_arg)

    return "# '{0}' has no equivalent here".format(kind)


def _chain_marker_line(action: dict, at) -> str:
    """The .addRelative...Marker(...) call one action becomes, or None.

    Every action becomes a print() of its own label, whichever kind of action
    it is -- a motor picker or step 3.3's own code. fll_run_template.py says
    up front that a marker only ever runs in the simulator, which has no
    motors to call, so the real code has nowhere to go here; it lives in the
    generated run() instead (see hub_module_code_text).
    """
    if not isinstance(at, dict):
        return None

    label = str(action.get("label") or action.get("id") or "action")
    printed = label.replace("\\", "\\\\").replace('"', '\\"')

    if "cm" in at:
        return '.addRelativeDisplacementMarker({0}, lambda: print("{1}"))'.format(
            at["cm"], printed)

    if "ms" in at:
        return '.addRelativeTemporalMarker({0}, lambda: print("{1}"))'.format(
            at["ms"], printed)

    return None


def _builder_chain_text(start: dict, blocks: list, needs_constraints: bool = False) -> str:
    """The desktop tool's own idiom, built from this run -- step 3.4.

    For pasting into fll_run_template.py's build(sim), replacing "EDIT ME 2".
    Uses the template's own call form, TrajectoryBuilder(sim, Pose, preset),
    rather than the sim-free form build_run itself uses -- this text is meant
    to run in the simulator, not headlessly. The pose is written out in full
    rather than naming START_POSE, so pasting this is correct even when the
    file's own START_POSE is something else.

    needs_constraints (step 4.5): a speed limit's Constraints2D/Constraints
    calls are real, not a print() stand-in -- unlike an action, there is
    nothing about them that only makes sense in the simulator, so they are
    the actual code, verbatim. But fll_run_template.py's own imports do not
    include them (`from pythfinder import Pose, TrajectoryBuilder`), so a
    leading note says what to add rather than leaving a pasted NameError to
    explain itself.
    """
    pose = start or {}
    preamble = "(TrajectoryBuilder(sim, Pose({0}, {1}, {2}), FLL_FIELD)".format(
        pose.get("x", 0), pose.get("y", 0), pose.get("head", 0))

    note = (
        "# needs: from pythfinder import Constraints, Constraints2D\n"
        if needs_constraints else ""
    )

    if not blocks:
        return note + preamble + "\n\n        .build())\n"

    body = "\n\n".join(
        "\n".join("        " + line for line in block)
        for block in blocks)

    return note + preamble + "\n\n" + body + "\n\n        .build())\n"


def speed_limit_of(step: dict, index: int):
    """This step's speed in cm/s, or None for the robot's own speed --
    step 6.1. It may be slower or faster than the robot's own. Returns
    (cm_s, problem): problem is a Diagnostic to record, or None. Shared with driveProgram.py, so the preview and the hub file refuse
    exactly the same limits.

    A limit covers the step's whole straight part, nothing finer. 4.5's
    from/to "speedLimits" list is refused rather than guessed at: the web
    page converts it when a run is opened (upgradeRun in store.ts), so only a
    hand-edited or never-reopened file still has one.
    """
    if step.get("speedLimits"):
        return None, Diagnostic.error(
            "this step's speed limit is in an old format, from before a limit "
            "covered the whole step",
            step = index,
            suggestion = "open the run in the planner again to convert it")

    raw = step.get("speedLimit_cm_s")

    if raw is None:
        return None, None

    if step.get("type") not in DRIVING_STEPS:
        return None, Diagnostic.error(
            "a speed in cm/s only makes sense on a step that drives somewhere",
            step = index,
            suggestion = "move it to a Drive, Go to point, or Go to pose step")

    try:
        cm_s = float(raw)
    except (TypeError, ValueError):
        return None, Diagnostic.error("this step needs a speed in cm/s", step = index)

    if not math.isfinite(cm_s) or cm_s <= 0:
        return None, Diagnostic.error(
            "a step's speed has to be a positive speed",
            step = index,
            suggestion = "pick a speed above 0 cm/s")

    return cm_s, None


def turn_rate_of(step: dict, index: int):
    """This turn's own speed in degrees per second, or None for the robot's
    own -- the turn step's counterpart to speed_limit_of, and shared with
    driveProgram.py the same way. Returns (deg_s, problem).

    A separate field from speedLimit_cm_s on purpose: one is cm/s along a
    straight, the other °/s of heading, and a single field meaning either
    depending on the step would sooner or later be read in the wrong unit.
    """
    raw = step.get("turnRate_deg_s")

    if raw is None:
        return None, None

    if step.get("type") != "turn":
        return None, Diagnostic.error(
            "a turn speed only makes sense on a Turn step",
            step = index,
            suggestion = "move it to a Turn step")

    try:
        deg_s = float(raw)
    except (TypeError, ValueError):
        return None, Diagnostic.error("a turn speed needs a speed", step = index)

    if not math.isfinite(deg_s) or deg_s <= 0:
        return None, Diagnostic.error(
            "a turn speed has to be a positive speed",
            step = index,
            suggestion = "pick a speed above 0 °/s")

    return deg_s, None


def top_speed_cm_s(description) -> float:
    """The fastest this robot can really drive, in cm/s -- its measured top
    speed. Infinite (so: no cap) for a robot too incomplete to say."""
    try:
        top = robot_from_description(description).REAL_MAX_VEL
    except (KeyError, TypeError, ValueError):
        return math.inf

    return top if top > 0 else math.inf


def top_turn_rate_deg_s(description, pivot = None) -> float:
    """The fastest this robot can really turn, in degrees per second: its
    wheels at top speed, half a track width from the centre of a spin, or a
    whole one from the held wheel of a pivot."""
    top = top_speed_cm_s(description)

    if math.isinf(top):
        return top

    track_width = robot_from_description(description).kinematics.track_width
    radius = track_width / 2 if pivot in (None, "center") else track_width

    return round(math.degrees(top / radius), 1) if radius > 0 else math.inf


def cap_at_top_speed(speed, top: float, unit: str, index: int):
    """A step's own speed, held to what the robot can really do. Returns
    (speed, problem), and is shared with driveProgram.py so the preview and
    the hub file hold a speed to the same number."""
    if speed is None or speed <= top:
        return speed, None

    return top, Diagnostic.warning(
        "this speed is more than the robot can do, so it will go at its top "
        "speed of {0} {1}".format(_round_speed(top), unit),
        step = index,
        suggestion = "pick a speed of {0} {1} or less"
                     .format(_round_speed(top), unit))


def _planned_speed(speed: float, hub_normal: float, planner_normal: float) -> float:
    """What the preview plans a step's own speed at.

    With DriveBase numbers the two normals are the same and this changes
    nothing. A robot without them is planned at the library's 27.7 cm/s but
    driven at 20. So
    a speed between the two is faster on the robot, yet planning it as typed
    would draw it *slower* than a step with no speed at all. A faster speed
    therefore never plans below the planner's normal, nor a slower one above.
    """
    if speed > hub_normal:
        return max(speed, planner_normal)

    return min(speed, planner_normal)


def _round_speed(cm_s: float):
    """20.0 reads as 20, 12.5 stays 12.5 -- for a diagnostic's wording."""
    rounded = round(cm_s, 1)
    return int(rounded) if rounded == int(rounded) else rounded


def _speed_limit_line(cm: float, cm_s, own_limits: Constraints2D = None) -> str:
    """The .addRelativeDisplacementConstraints(...) call a limit becomes in
    the chain view -- slowing down at the start of a limited step, or (cm_s
    None) handing the robot's own speed back at the start of the next step
    that drives.

    Unlike an action's print() stand-in, this is the actual call the run
    itself makes -- a constraint is not simulator-only, so there is nothing
    to substitute. Constraints2D() bare restores the library's own defaults,
    which is what a headless build's default robot already carries too (see
    FLL_ROBOT's own constraints in robotConfig.py).

    One marker per change, not a slow/restore pair per step: setting a
    constraint changes the planned speed ceiling from that point *for the
    rest of the run* (trajectoryBuilder.py's __process_relative_constraints,
    `self.CONSTRAINTS = the_chosen_one.constraints`), so the next step that
    drives at a different speed is what ends it -- exactly as the hub file's
    drive.settings() calls do (_Moves.speed in driveProgram.py).
    """
    if own_limits is not None:
        # a robot planned at its DriveBase's numbers: every one is spelled
        # out, since the defaults are not its own
        constraints = "Constraints2D({0})".format(", ".join(
            "{0} = Constraints({1}, {2}, {2})".format(
                name, round(limit.MAX_VEL, 5), round(limit.ACC, 5))
            for name, limit in (("linear", own_limits.linear),
                                ("angular", own_limits.angular),
                                ("pivot", own_limits.pivot))))
    else:
        constraints = ("Constraints2D()" if cm_s is None else
                       "Constraints2D(linear = Constraints(vel = {0}))".format(cm_s))

    return ".addRelativeDisplacementConstraints({0}, {1})".format(cm, constraints)


def _described_step(segment_index, segment_owner):
    """Translate a builder segment number back into a described step number."""
    if segment_index is None:
        return None

    if 0 <= segment_index < len(segment_owner):
        return segment_owner[segment_index]

    return None


def _step_times(builder, segment_owner: list, steps: list) -> list:
    """When each described step runs, in trajectory time.

    The page needs this to say which step is happening at a given moment, and
    to light up one step's share of the path.

    Merged steps are the awkward case, and the two kinds of merge want
    different answers.

    Consecutive drives in one direction become a single acceleration profile.
    The second drive genuinely has no slice to point at -- the robot never
    slows between them -- so it reports the moment the segment finishes as both
    its start and its end, and the row says "joined to the step above".

    Consecutive arm steps also share a segment, because they are waits. But
    they are not one motion: they happen strictly one after another, and the
    segment is already as long as their estimates together. Giving the second
    one zero length would tell a team member that a step the robot genuinely
    waits for is free, so each takes its own share by its own estimate.
    """
    ends = {}

    for segment, owner in enumerate(segment_owner):
        if segment < len(builder.step_ends):
            ends[owner] = builder.step_ends[segment]

    timed = []
    previous = 0

    for index, step in enumerate(steps):
        kind = step.get("type") if isinstance(step, dict) else None

        if index in ends:
            ends_at = ends[index]
        elif kind == "armStep":
            # merged into an earlier wait: take our own share of it
            ends_at = previous + arm_step_ms(step)
        else:
            ends_at = previous

        timed.append({"index": index,
                      "type": kind,
                      "starts_ms": previous,
                      "ends_ms": ends_at})

        previous = ends_at

    return timed


def _poses(trajectory, every_ms: int) -> list:
    states = trajectory.STATES

    if not states:
        return []

    kept = list(states[::max(1, every_ms)])

    if kept[-1] is not states[-1]:
        kept.append(states[-1])

    return [{"t": state.time,
             "x": round(state.pose.x, 2),
             "y": round(state.pose.y, 2),
             "head": round(state.pose.head, 2)}
            for state in kept]


def _nothing_to_drive(name: str, diagnostics: list) -> dict:
    return {"version": VERSION,
            "name": name,
            "ok": False,
            "total_ms": 0,
            "steps": [],
            "poses": [],
            "markers": [],
            "diagnostics": [problem.as_dict() for problem in diagnostics],
            "module_text": None,
            "builder_source": None}
