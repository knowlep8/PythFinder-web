from pythfinder.Components.BetterClasses.mathEx import Pose
from pythfinder.Trajectory.Control.feedforward import Pose, ProfileState
from pythfinder.Trajectory.Kinematics.generic import Pose
from pythfinder.Trajectory.Segments.Primitives.generic import *
from pythfinder.Trajectory.Control.feedforward import *
from pythfinder.Trajectory.Segments.Primitives.generic import MotionState

# What a turn can spin around: the middle of the axle (both wheels drive,
# opposite ways), or one wheel that stays still while the other drives
PIVOTS = ("center", "left", "right")


def check_pivot(pivot) -> str:
    """None means the middle, as every turn did before pivots existed."""
    if pivot is None:
        return "center"

    if pivot not in PIVOTS:
        raise ValueError("a turn pivots on one of {0}, not '{1}'".format(
            ", ".join(PIVOTS), pivot))

    return pivot


class AngularSegment(MotionSegment):
    """Turn to face an absolute heading.

    pivot = "center" spins in place: the pose stays put and only the heading
    changes. pivot = "left" or "right" holds that wheel still and drives the
    other one, so the robot turns around the still wheel instead -- the pose
    point (the middle of the axle) swings along an arc of radius
    track_width / 2. Which wheel is held and which way the robot turns
    together decide whether it rolls forwards or backwards through the arc:
    right wheel held turning clockwise goes forwards, anticlockwise
    backwards, and the mirror for the left wheel.

    A pivot runs at half the angular limits of a spin: the moving wheel is
    twice as far from the centre of rotation, so at the same rate of turn it
    would go twice as fast as either wheel does in a spin. Halving keeps the
    wheel's own speed where a spin already has it. pivot_constraints, when
    given, are used instead: a DriveBase has pivot limits of its own.

    max_rate_deg_s is how fast the heading may change for this one turn, in
    degrees per second -- a slower or faster turn, not a different one. Up to
    the robot's own limit it only ever lowers it (halved first, for a pivot);
    above that limit it replaces it. Acceleration is left alone, so a short
    turn may never reach a raised limit.
    """

    def __init__(self,
                 last_state: MotionState,
                 constraints: Constraints,
                 kinematics: Kinematics,
                 angle_deg: float,
                 reversed: bool = False,
                 pivot: str = "center",
                 max_rate_deg_s: float | None = None,
                 pivot_constraints: Constraints | None = None):
    
        self.last_state = last_state
        self.constraints = constraints
        self.kinematics = kinematics
        self.target = angle_deg
        self.reversed = reversed
        self.pivot = check_pivot(pivot)
        self.max_rate_deg_s = max_rate_deg_s
        self.pivot_constraints = pivot_constraints
        self.built = False

        # early exit when empty segment
        if last_state is None:
            return None
        
        super().__init__(last_state)
        
        self.diff = (math.radians(find_shortest_path(angle_deg, last_state.pose.head))
                                    if not reversed else
                     math.radians(find_longest_path(angle_deg, last_state.pose.head))
        )
        
        self.sign = signum(self.diff)
        self.diff = abs(self.diff)

        self.profile_states: List[ProfileState] = []
        self.profiles: List[MotionProfile] = []
        
        
        self.profiles.append(MotionProfile(self.diff, self.__limits(constraints, pivot_constraints),
                                    start_velocity = self.last_state.velocities.ANG_VEL,
                                    end_velocity = 0,
                                    start_time_ms = self.start_time,
                                    start_distance = 0)
        )
    


    def add_constraints_segm_time(self, time: int, constraints2d: Constraints2D, auto_build: bool = True):
        if not self.built:
            print("\n\ncan't add profile without generating")
            return None

        new_start_time = self.states[time].time
        new_start_distance = self.profile_states[time].dis
        new_start_velocity = self.profile_states[time].vel

        previous = 0
        for i in range(len(self.profiles) - 1):
            previous += self.profiles[i].distance
        distance = self.profile_states[-1].dis - new_start_distance + previous


        self.profiles.append(MotionProfile(distance, self.__limits(constraints2d.angular,
                                                                   constraints2d.pivot),
                                           new_start_velocity,
                                           0,
                                           new_start_time,
                                           new_start_distance)
        )

        if self.profiles[-1].NOT_DEFINED:
            print("\n\nconstraints impossible to satisfy without compromising continuity")
            print("'PROFILE NOT DEFINED' error")
            self.profiles.pop()

        else:
            # update the previous profile to end when the new one starts
            self.profiles[-2] = self.profiles[-2].copy(
                distance = new_start_distance - previous,
                end_velocity = new_start_velocity
            )

            if time == 0:
                self.profiles.pop(-2)

            self.built = False
            if auto_build: self.generate()

    def __limits(self, constraints: Constraints,
                 pivot_constraints: Constraints | None) -> Constraints:
        # see the class docstring for both
        normal = constraints.MAX_VEL

        if self.pivot != "center":
            constraints = (pivot_constraints if pivot_constraints is not None else
                           Constraints(constraints.MAX_VEL / 2,
                                       constraints.ACC / 2,
                                       constraints.DEC / 2))

        if self.max_rate_deg_s is not None:
            rate = math.radians(self.max_rate_deg_s)

            constraints = Constraints(rate if rate > normal else
                                      min(constraints.MAX_VEL, rate),
                                      constraints.ACC,
                                      constraints.DEC)

        return constraints

    def __side(self) -> int:
        """+1 for the right wheel held, -1 for the left, 0 for a spin."""
        return {"center": 0, "right": 1, "left": -1}[self.pivot]

    def motion_from_profile_state(self, t: int, profile_state: ProfileState) -> MotionState:
        ang, ang_vel, ang_acc = profile_state.tuple()
        ang, ang_vel = ang * self.sign, ang_vel * self.sign

        self.profile_states.append(profile_state)
        self.current_pose = self.last_state.pose + Pose(0, 0, math.degrees(ang))

        # A positive angular velocity speeds the left wheel up and the right
        # one down (TankKinematics.inverse), and adds to the heading -- so a
        # heading increasing is the robot turning to its own right, and the
        # robot's right-hand side points at heading + 90:
        #     forward(h) = (cos h, sin h)     right(h) = (-sin h, cos h)
        #
        # With wheel `side` held still (+1 right, -1 left), that wheel sits
        # at  C = P0 + side * r * right(h0)  for the whole turn, and the pose
        # point is always  P(h) = C - side * r * right(h).  Its velocity,
        # differentiated through h, is  side * r * omega * forward(h)  --
        # so the robot-centric forward speed is side * r * omega, and
        # TankKinematics.inverse gives the held wheel exactly zero.
        side = self.__side()
        VEL = Point()

        if side != 0:
            r = self.kinematics.track_width / 2
            h0 = self.last_state.pose.rad()
            h = self.current_pose.rad()

            # P(h) - P0 = side * r * (right(h0) - right(h))
            self.current_pose.x += side * r * (-math.sin(h0) + math.sin(h))
            self.current_pose.y += side * r * (math.cos(h0) - math.cos(h))

            VEL = Point(side * r * ang_vel * math.cos(h),
                        side * r * ang_vel * math.sin(h))

        ANG_VEL = ang_vel
                
        return MotionState(time = t,
                           field_vel = ChassisState(VEL, ANG_VEL),
                           displacement = self.last_state.displacement,
                           pose = self.current_pose.copy(),
                           profile_state = profile_state
        )
    
        
                



    def get_action(self) -> MotionAction:
        return MotionAction.TURN
    
    def copy(self, last_state: MotionState, constraints2d: Constraints2D = None):
        return AngularSegment(last_state,
                              constraints2d.angular if constraints2d is not None else self.constraints,
                              self.kinematics,
                              self.target,
                              self.reversed,
                              self.pivot,
                              self.max_rate_deg_s,
                              constraints2d.pivot if constraints2d is not None else self.pivot_constraints)
        