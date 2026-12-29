#!/usr/bin/env python3
"""
gait_controller.py - turns /cmd_vel into footsteps, so the robot walks.

Nav2 publishes a body velocity; this robot has twelve position-controlled
leg joints and no idea what a velocity is. This node is the layer between.
The legs genuinely carry the robot: nothing pushes the trunk, and the only
thing that moves it across the floor is friction at the feet.

How it works
------------
Each foot has a neutral position under its hip. A trot runs the two diagonal
pairs out of phase - FL+RR, then FR+RL - so two feet are always on the
ground. A foot in STANCE is planted, so it tracks backwards through the body
frame at exactly the speed the body should be going forwards; a foot in SWING
lifts and returns to the front. Feed those foot positions through the leg's
inverse kinematics and you get joint angles.

The velocity the body ends up with is therefore a consequence of where the
feet are put, not something commanded directly - which is the whole point of
choosing a real gait, and also why it will never track /cmd_vel perfectly.
Feet slip, stance legs fight each other, and the robot pitches as the
diagonal swaps. Expect maybe 70-90% of the commanded speed.

Frames and signs
----------------
Body frame is the URDF's: +X forward, +Y left, +Z up, origin at base_link.
Legs are indexed by (sx, sy): sx=+1 front, sy=+1 left.
Joint sign convention matches the URDF - hip roll about +X, thigh and calf
pitch about +Y, so a standing leg is thigh +0.78 / calf -1.56.
"""

import math
import sys

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from sensor_msgs.msg import Imu, JointState
from std_msgs.msg import Float64MultiArray
from controller_manager_msgs.srv import ListControllers
from rclpy.qos import qos_profile_sensor_data

# The controller this node feeds, by control mode. Whichever is in use is
# checked by name on /controller_manager/list_controllers, because the node
# must not start easing into the stance until it is genuinely active - see the
# note in tick().
#
#   position   - leg_position_controller, twelve angles, and the joint is
#                held there by a stiff PID inside gazebo_ros2_control.
#   impedance  - joint_group_effort_controller, twelve TORQUES, computed here
#                by the law in _effort_command. The joint has no position loop
#                at all; what holds the robot up is the feedforward.
LEG_CONTROLLERS = {"position": "leg_position_controller",
                   "impedance": "joint_group_effort_controller"}

# The pose ros2_control.xacro gives the leg joints as initial_value, i.e.
# where the legs are the instant Gazebo inserts the model. The gait publishes
# exactly this until it has something better, so that whenever the controller
# activates the command already matches the robot and the error is only
# however far it has sagged. MUST match stand_* in const.xacro.
SPAWN_ROLL, SPAWN_PITCH, SPAWN_KNEE = 0.0, 0.78, -1.56

# ---------------------------------------------------------------- geometry
# These MUST match const.xacro. If a number moves there, move it here.
HIP_X = 0.3455      # base_link -> hip roll axis, along X
HIP_Y = 0.072       # base_link -> hip roll axis, along Y
ABAD_Y = 0.11       # hip roll axis -> thigh pitch axis, along Y
THIGH_L = 0.35
CALF_L = 0.35
FOOT_R = 0.04

# ------------------------------------------------------- masses, for torque
# Only needed by the impedance controller, which has to know what it is
# holding up. These MUST match const.xacro as well.
M_THIGH = 4.3
M_CALF = 1.25
M_FOOT = 0.12
M_LEG = M_THIGH + M_CALF + M_FOOT        # everything below the thigh axis
GRAV = 9.81

# Dry friction in Nm about hip, thigh and calf: roll_fric and leg_fric in
# const.xacro, which these MUST match.
JOINT_FRIC = (32.0, 6.0, 6.0)

# Where each link's centre of mass sits along it, as a fraction of its length,
# from the <origin> on the inertia blocks in leg.xacro. NOT 0.5: the thigh
# carries its actuator high and the calf is bottom-heavy, and the difference
# is 16% of the gravity feedforward at the thigh.
COM_THIGH = 0.42
COM_CALF = 0.45

# Whole-robot weight, which is what the four feet have to react between them.
# trunk 29.5 + head 1.4 + lidar 0.82 + bracket 0.45 + arm mount 1.25
# + arm links 3.28 + jaws 0.12 + four legs 4*7.77 = 67.90 kg.
# Recount it if a mass changes in const.xacro: the impedance controller carries
# the robot on this number, and getting it wrong is a permanent sag or a hop.
BODY_WEIGHT = 67.90 * GRAV

# joint limits from const.xacro
ROLL_LO, ROLL_HI = -0.87, 0.87
PITCH_LO, PITCH_HI = -2.60, 1.00
KNEE_LO, KNEE_HI = -2.72, -0.60

# leg order must match the controller's joint list
LEGS = (("FL", 1.0, 1.0), ("FR", 1.0, -1.0),
        ("RL", -1.0, 1.0), ("RR", -1.0, -1.0))
JOINTS = [f"{p}_{j}_joint" for p, _, _ in LEGS for j in ("hip", "thigh", "calf")]

# Three gaits. Trot differs from the other two in stability, not speed; crawl
# and walk differ only in which foot follows which.
#
# TROT lifts a diagonal pair at a time, so only two feet are ever down and the
# robot spends the whole cycle balancing on a line through its middle. It is
# the default, and it needs torque-controlled legs (control_mode "impedance"),
# where it is the smoothest gait here. Position-controlled legs cannot share
# the load between the two feet, and on those it barely travels.
#
# CRAWL lifts ONE foot at a time at duty 0.8, so three feet are always planted
# and the robot is statically stable: stop it mid-stride and it simply stands.
# It is a good deal slower, which for navigation costs nothing - Nav2 is given
# the real speed limit and plans around it.
PHASE_OFFSET = {
    "trot": {"FL": 0.0, "RR": 0.0, "FR": 0.5, "RL": 0.5},
    # A leg swings when phase + offset passes the duty, so the HIGHEST offset
    # swings first. One foot at a time, RL -> FR -> RR -> FL: each rear foot is
    # followed by the front foot diagonally opposite.
    "crawl": {"FL": 0.0, "RR": 0.25, "FR": 0.5, "RL": 0.75},
    # One foot at a time, RR -> FR -> RL -> FL: each rear foot is followed by
    # the front foot on the SAME side (a lateral-sequence walk). Read frame by
    # frame off a video of a Boston Dynamics Spot, youtube f0IcmHEV0Yk at
    # 8.5-10 s and 32.4-35.5 s: lifts about 0.41 s apart, about 0.28 s in the
    # air, i.e. a 1.6 s cycle at duty 0.83. Timings are +-0.07 s, one frame.
    "walk": {"RR": 0.75, "FR": 0.5, "RL": 0.25, "FL": 0.0},
}
# Planted fraction of the cycle. A crawl needs more than 0.75, or two feet are
# in the air at once and it is no longer statically stable - the offsets are
# 0.25 apart, so a swing may occupy at most a quarter of the cycle.
#
# This was briefly 0.80, for a 0.32 s swing instead of 0.24 s, on the reasoning
# that a slower swing is a gentler one. It is, and it also leaves only 0.05 of
# margin against two feet being airborne together, which is most of the static
# stability margin spent on a cosmetic gain. The robot fell mid-turn at a
# doorway, rolling to -0.77 rad, having been reliable at 0.85. The smoothness
# in this gait comes from the SHAPE of the swing - see _swing - and not from
# how long it lasts, so the duty went back up and the smoothness stayed.
DUTY = {"trot": 0.5, "crawl": 0.85, "walk": 0.83}
# Cycle time (s) and foot lift (m) each gait was measured with. They belong
# together: gait.gait:=walk on its own has to get the walk's timing back.
PERIOD = {"trot": 0.70, "crawl": 1.60, "walk": 1.60}
STEP_HEIGHT = {"trot": 0.06, "crawl": 0.08, "walk": 0.08}
# Impedance mode only: friction compensation (imp_fric) and turn_slip.
# A trot turns by small quick sideways foot movements, about 0.05 rad at the
# hip, and the 32 Nm of dry friction there ate most of the torque: 0.3 rad/s
# commanded on the spot gave 0.13, and Nav2 never reached its goal heading.
# With 0.9 it gives 0.31. The body then slides inwards in a turn, not
# outwards, so turn_slip changes sign. The other gaits keep the values they
# were tested with.
IMP_FRIC = {"trot": 0.9, "crawl": 0.0, "walk": 0.0}
TURN_SLIP = {"trot": -0.09, "crawl": 0.09, "walk": 0.09}

# Which way the balance shift goes. Set by experiment: see the comment on the
# attitude feedback in tick(). -1.0 reverses it.
BAL_SIGN = 1.0


def clamp(v, lo, hi):
    return lo if v < lo else hi if v > hi else v


def leg_ik(x, y, z, sx, sy):
    """Foot position in BODY frame -> (hip, thigh, calf) angles.

    Returns None if the point is out of reach, rather than quietly handing
    back a bent-double leg: a silent clamp here shows up much later as the
    robot sagging on one corner for no visible reason.
    """
    dx = x - sx * HIP_X
    dy = y - sy * HIP_Y
    dz = z

    # The hip roll swings the whole leg plane about X. In that plane the leg
    # hangs a signed ABAD_Y to the side and some distance straight down.
    off = sy * ABAD_Y
    r2 = dy * dy + dz * dz - off * off
    if r2 < 1e-6:
        return None                      # foot is inside the hip
    z_leg = -math.sqrt(r2)               # always below the hip
    q1 = math.atan2(dz, dy) - math.atan2(z_leg, off)

    # Two-link planar arm in the rolled plane: thigh then calf.
    #
    # MIND THE SIGN OF X. Rotating the leg vector (0, 0, -L) about +Y by q
    # gives x = -L*sin(q), not +L*sin(q), so forward kinematics here is
    #     x_leg = -(a*sin(q2) + b*sin(q2+q3))
    #     z_leg = -(a*cos(q2) + b*cos(q2+q3))
    # and the IK wants -dx, not dx.
    #
    # Getting this backwards does not fail any obvious check. In the stance
    # the thigh and calf terms cancel exactly - 0.35*sin(0.78) +
    # 0.35*sin(-0.78) = 0 - so the robot stands correctly, the legs track
    # their commands to 0.01 rad, and the gait looks right in every number
    # you can read off a topic. It just puts each foot on the wrong side of
    # its hip, so the robot walks BACKWARDS when told to go forwards, and
    # mostly fights itself: measured 0.29 m of travel in the wrong direction
    # where 0.73 m forwards was asked for.
    reach2 = dx * dx + z_leg * z_leg
    c3 = (reach2 - THIGH_L * THIGH_L - CALF_L * CALF_L) / (2 * THIGH_L * CALF_L)
    if c3 < -1.0 or c3 > 1.0:
        return None                      # out of reach
    q3 = -math.acos(c3)                  # knee folds backwards: negative
    q2 = math.atan2(-dx, -z_leg) - math.atan2(CALF_L * math.sin(q3),
                                              THIGH_L + CALF_L * math.cos(q3))
    return q1, q2, q3


def leg_fk(q1, q2, q3, sx, sy):
    """(hip, thigh, calf) angles -> foot position in BODY frame.

    The inverse of leg_ik, written out independently so the two can be
    checked against each other.
    """
    x_leg = -(THIGH_L * math.sin(q2) + CALF_L * math.sin(q2 + q3))
    z_leg = -(THIGH_L * math.cos(q2) + CALF_L * math.cos(q2 + q3))
    off = sy * ABAD_Y
    # the hip roll rotates (y, z) of everything below it about X
    y = off * math.cos(q1) - z_leg * math.sin(q1)
    z = off * math.sin(q1) + z_leg * math.cos(q1)
    return sx * HIP_X + x_leg, sy * HIP_Y + y, z


def leg_jacobian(q1, q2, q3, sy):
    """d(foot position in body frame) / d(hip, thigh, calf). Three rows of 3.

    Needed because a torque controller has to convert between the force it
    wants at the FOOT and the torques it can actually command at the joints.
    The relation is tau = J^T f for a force f applied TO the foot, so holding
    the robot up against a ground reaction f means commanding -J^T f.

    Differentiated from leg_fk by hand rather than by finite difference: this
    runs twelve times per tick at 200 Hz, and a numerical Jacobian would be
    thirty-six extra forward-kinematics calls per tick for no accuracy.
    leg_jacobian is checked against leg_fk in check_jacobian below.
    """
    s1, c1 = math.sin(q1), math.cos(q1)
    s2, c2 = math.sin(q2), math.cos(q2)
    s23, c23 = math.sin(q2 + q3), math.cos(q2 + q3)

    x_leg = -(THIGH_L * s2 + CALF_L * s23)
    z_leg = -(THIGH_L * c2 + CALF_L * c23)
    off = sy * ABAD_Y

    # X does not depend on the hip roll at all - roll is about the X axis.
    jx = (0.0, z_leg, -CALF_L * c23)
    # Y and Z are the rolled (y, z) of the in-plane solution, so they pick up
    # dz_leg/dq = (-x_leg, CALF_L*s23) through the rotation.
    jy = (-off * s1 - z_leg * c1, s1 * x_leg, -s1 * CALF_L * s23)
    jz = (off * c1 - z_leg * s1, -c1 * x_leg, c1 * CALF_L * s23)
    return jx, jy, jz


def leg_gravity(q1, q2, q3, sy):
    """Joint torques that hold the LEG'S OWN mass up, in this pose.

    Separate from the load the foot carries. A swinging leg touches nothing,
    so this is the whole of its feedforward; a planted leg needs this as well
    as its share of the body weight.

    It is tau = dU/dq for U = sum(m_i * g * z_i), with each link's centre of
    mass at the middle of the link. Leaving it out is not subtle: the thigh
    and calf droop under their own 5.7 kg until the position error is large
    enough for the stiffness term to carry them, which is a visible crouch.
    """
    s1, c1 = math.sin(q1), math.cos(q1)
    s2, c2 = math.sin(q2), math.cos(q2)
    s23, c23 = math.sin(q2 + q3), math.cos(q2 + q3)

    # In-plane height of each centre of mass below the thigh pitch axis.
    z_t = -COM_THIGH * THIGH_L * c2
    z_c = -(THIGH_L * c2 + COM_CALF * CALF_L * c23)
    z_f = -(THIGH_L * c2 + CALF_L * c23)

    d2 = (M_THIGH * COM_THIGH * THIGH_L * s2
          + M_CALF * (THIGH_L * s2 + COM_CALF * CALF_L * s23)
          + M_FOOT * (THIGH_L * s2 + CALF_L * s23))
    d3 = (M_CALF * COM_CALF + M_FOOT) * CALF_L * s23

    # The hip roll carries the whole leg, hanging a lateral ABAD_Y to the side.
    z_com = (M_THIGH * z_t + M_CALF * z_c + M_FOOT * z_f) / M_LEG
    off = sy * ABAD_Y
    t1 = GRAV * M_LEG * (off * c1 - z_com * s1)
    # World height is off*sin(q1) + z_plane*cos(q1), so the in-plane gradients
    # reach the joint through cos(q1).
    return t1, GRAV * c1 * d2, GRAV * c1 * d3


def foot_loads(feet, weights, total, com=(0.0, 0.0)):
    """Vertical load per foot that carries `total` with no net moment.

    feet    [(x, y)] in the body frame
    weights willingness to carry load, 0 for a foot in the air. Ramping one
            towards 0 before lift-off moves the load off that foot smoothly.
    Solves  sum f = total,  sum f*x = total*com_x,  sum f*y = total*com_y
    for the least weighted-norm f. With three feet down it is the only
    solution; an equal third each is NOT a solution unless the centre of mass
    is at the triangle's centroid, and the error tips the body. Returns None
    when the feet do not span an area (a trot's diagonal pair).
    """
    A = [[1.0, x, y] for x, y in feet]
    b = [total, total * com[0], total * com[1]]
    m = [[sum(w * a[i] * a[j] for w, a in zip(weights, A)) for j in range(3)]
         for i in range(3)]

    def det(k):
        return (k[0][0] * (k[1][1] * k[2][2] - k[1][2] * k[2][1])
                - k[0][1] * (k[1][0] * k[2][2] - k[1][2] * k[2][0])
                + k[0][2] * (k[1][0] * k[2][1] - k[1][1] * k[2][0]))
    d = det(m)
    if d < 1e-4:
        return None
    lam = [det([[b[r] if c == i else m[r][c] for c in range(3)]
                for r in range(3)]) / d for i in range(3)]
    f = [max(0.0, w * sum(l * v for l, v in zip(lam, a)))
         for w, a in zip(weights, A)]          # a foot cannot pull
    t = sum(f)
    return [v * total / t for v in f] if t > 0.0 else None


def check_jacobian(log):
    """Check leg_jacobian against a finite difference of leg_fk.

    Cheap, and it earns its place: the analytic Jacobian is the only thing
    deciding how the body weight is split between the thigh and the knee, and
    a wrong column does not fail visibly - the robot stands, slightly crouched,
    and the stiffness term quietly makes up the difference. It shows up later
    as a gait that cannot carry itself.
    """
    eps = 1e-6
    worst = 0.0
    for _, sx, sy in LEGS:
        for q in ((0.0, 0.78, -1.56), (0.18, 0.60, -1.30), (-0.25, 0.95, -2.10)):
            cols = leg_jacobian(*q, sy)
            for k in range(3):
                hi = list(q)
                lo = list(q)
                hi[k] += eps
                lo[k] -= eps
                a = leg_fk(*hi, sx, sy)
                b = leg_fk(*lo, sx, sy)
                num = [(p - r) / (2 * eps) for p, r in zip(a, b)]
                for row in range(3):
                    worst = max(worst, abs(num[row] - cols[row][k]))
    if worst > 1e-4:
        raise RuntimeError(
            f"leg Jacobian disagrees with the FK by {worst:.2e} - the torque "
            "controller would distribute the body weight wrongly")
    log(f"Jacobian agrees with the FK to {worst:.2e}")


def check_ik(log):
    """Round-trip the IK against the FK before trusting either.

    This exists because a sign error in the leg's X axis survived every
    other check: the robot stood correctly, the joints tracked to 0.01 rad,
    and it still walked backwards. In the stance the thigh and calf terms
    cancel, so ONLY off-axis points expose it - hence the deliberately
    asymmetric samples below.
    """
    worst = 0.0
    for name, sx, sy in LEGS:
        for dx in (-0.12, 0.0, 0.12):
            # dy spans the widened stance: nominal is now pushed out by
            # stance_width, so the test points must reach past it.
            for dy in (-0.06, 0.0, 0.07, 0.14):
                for h in (0.34, 0.38, 0.44):
                    want = (sx * HIP_X + dx, sy * (HIP_Y + ABAD_Y) + dy, -h)
                    q = leg_ik(*want, sx, sy)
                    if q is None:
                        raise RuntimeError(
                            f"{name}: IK cannot reach {want}, which it should")
                    got = leg_fk(*q, sx, sy)
                    worst = max(worst, max(abs(a - b) for a, b in zip(want, got)))
    if worst > 1e-6:
        raise RuntimeError(
            f"leg IK and FK disagree by {worst:.6f} m - the leg model is wrong, "
            "and the robot will walk in the wrong direction")
    log(f"IK/FK round trip agrees to {worst:.2e} m")


class GaitController(Node):

    def __init__(self):
        super().__init__("gait_controller")

        p = self.declare_parameter
        p("gait", "trot")           # trot (diagonal pairs), walk or crawl
        gait = self.get_parameter("gait").value
        # 0.38 rather than 0.42. A quadruped's stance is only 0.364 m wide
        # between the feet, so it is a tall narrow thing and the centre of
        # mass is what decides whether a turn is survivable. It fell over
        # mid-turn at 0.42; the lower body also shortens the lever the legs
        # work against.
        p("body_height", 0.38)
        p("step_height", 0.0)       # how high a foot lifts; 0 = the gait's default
        p("gait_period", 0.0)       # seconds per cycle; 0 = the gait's default
        p("duty", 0.0)              # planted fraction; 0 = the gait's default
        p("stance_width", 0.07)   # feet pushed out from under the hips
        p("sway_x", 0.035)          # body shift along X, for static stability
        p("sway_y", 0.055)          # body shift along Y, ditto
        p("rate", 200.0)            # Hz the joint commands go out at
        p("stand_time", 2.5)        # seconds to ease into the stance at start
        p("js_wait", 60.0)          # how long to wait for /joint_states first
        p("ctrl_wait", 90.0)        # how long to wait for the leg controller
        # A crawl at duty 0.8 moves the body for only a fifth of each leg's
        # cycle, so the top speed is a fraction of a trot's. These are what
        # the gait can actually deliver, and nav2_params.yaml must agree with
        # them: promise Nav2 more and it plans paths the robot cannot follow.
        p("max_vx", 0.18)
        p("max_vy", 0.08)
        # Turning is the least stable thing this gait does, and it is what
        # put the robot on its side. In a turn the stance feet have to sweep
        # arcs while the body rotates under them, so the support triangle is
        # moving and rotating at once; straight-line walking only translates
        # it. 0.22 rad/s is about 16 s for a half turn, which is slow, and
        # slow is the point.
        p("max_wz", 0.30)
        p("accel_lin", 0.6)         # m/s^2 the command is allowed to change
        p("accel_ang", 1.5)         # rad/s^2
        p("cmd_timeout", 0.5)       # stop if /cmd_vel goes quiet
        # Metres, by gait (TURN_SLIP); the figures here are the walk's.
        # On torque-controlled legs the body does not turn about its
        # own centre, it slides outwards: 3.0 cm/s to the right in a 0.2 rad/s
        # left turn, enough to drift 30 cm into something it was steering
        # round. A sideways command of turn_slip * wz cancels that. Used in
        # impedance mode only, which is where it was measured. 0 turns it off.
        p("turn_slip", TURN_SLIP.get(gait, 0.0))
        # Seconds. Smooths the command over about half a stride. A planted
        # foot's position is velocity times phase, so a change of command moves
        # every planted foot at once and scrubs it on the floor. Nav2 steers on
        # the body pose, which sways with every step, and was measured flipping
        # the turn command 2-5 times a second; the robot slid 45 cm sideways in
        # 1.3 m. Impedance mode only, where it was measured. 0 turns it off.
        p("cmd_tau", 0.8)
        # Slip compensation. A planted foot does not grip perfectly, so the
        # body advances less than the foot is drawn back: measured at 0.129 m/s
        # against 0.180 commanded, i.e. 72%. Nav2 is told the robot does 0.18,
        # plans on that basis, and then decides it is stuck when it does not
        # keep up, so the error matters beyond the speedometer. This scales the
        # commanded ground speed to make the delivered speed match the request.
        #
        # LEFT AT 1.0, because it does not work: the obvious 1.35 cut travel
        # from 4.64 m to 2.12 m over the same walk. The foot is already at the
        # limit of what the contact will carry, so a longer stride does not buy
        # more ground, it buys more slipping, and the losses grow faster than
        # the gain. The honest fix for the 28% shortfall is the other
        # direction - tell Nav2 what the robot actually does.
        p("slip_comp", 1.00)
        # Balance. Metres the trunk is shifted over the stance per radian of
        # lean, and per radian/second of lean rate. The scale to have in mind
        # is the support polygon: the feet are 0.50 m apart across and 0.69 m
        # along, so a centimetre or two of shift is already a real change in
        # margin, and the clamp below is deliberately tight.
        # OFF by default. One run each of the same 36 s forward walk, which is
        # NOT enough to separate most of these - read the caveat below first:
        #
        #   feedback            travel   roll rate rms   heading drift
        #   off                 4.64 m       0.914          0.028 rad
        #   off, repeat         3.24 m       0.439          0.505 rad
        #   per-foot height     1.68 m       0.358          0.559 rad
        #   rigid rotation      1.31 m       0.574          3.006 rad  (fell)
        #   body shift          2.24 m       0.793          0.574 rad
        #   body shift, flipped 3.41 m       1.058          0.250 rad
        #
        # THE REPEAT IS THE POINT. Two runs of the identical configuration
        # differ by 1.4 m of travel, a factor of two in roll rate, and 0.48 rad
        # of heading - as much as most of the rows differ from each other. So
        # this table cannot rank the middle of the field, and any conclusion
        # of the form "variant X is 20% better" drawn from one run each would
        # be reading noise. Several runs per variant would be needed.
        #
        # What it does support, because the effects are far outside that
        # spread: the rigid rotation is genuinely unstable - it fell over
        # while standing still and hit a peak roll rate of 14.7 rad/s, which
        # nothing else came close to - and the per-foot variant genuinely
        # trades travel for steadiness, being both the steadiest in roll and
        # the shortest-travelled by a wide margin.
        #
        # Left off because nothing here clearly beat leaving the loop open,
        # and an unproven controller is worse than no controller. The premise
        # is still sound - this gait cannot recover from a disturbance - but
        # the next thing to try is force control at the joints, not another
        # way of commanding position into a stiff one.
        p("balance", False)
        # How the balance correction is applied.
        #
        #   shift - move the BODY over the stance. The three attempts recorded
        #           above are all variants of this, because moving the body is
        #           the only correction a position-controlled leg can express:
        #           every foot shifts by the same vector, so no foot is asked
        #           to take a different load. Retested on the effort interface
        #           and it still fell (roll 0.774), so compliance did not
        #           rescue it - it was never the limitation here.
        #
        #   force - redistribute the VERTICAL LOAD between the planted feet:
        #           push harder with the feet on the side that is going down.
        #           This is the correction a real quadruped makes, and it was
        #           not available at all until the legs took torque commands,
        #           because under position control there is no way to say "this
        #           foot should carry more" - you can only command an angle and
        #           let the contact decide the force, which is the whole reason
        #           the earlier attempts had to work through body position.
        #
        #           It acts on the same feedforward that holds the robot up, so
        #           it costs nothing in tracking and cannot fight the gait's
        #           geometry: the feet stay exactly where the gait put them.
        #
        #           AND IT STILL DOES NOT WORK, which is worth recording
        #           plainly. Two runs of the crawl on the effort interface:
        #
        #             kp 2.5, kd 0.25 - fell, roll -0.876, travel 0.10 m
        #             kp 1.2, kd 0.04 - fell, roll +0.857, travel 1.80 m,
        #                               heading 1.53 rad off a straight command
        #
        #           against 2.57 m and no fall with the loop open. The second
        #           set is gentle enough not to be an obvious gain problem, and
        #           the heading error says what goes wrong: in a crawl the
        #           three planted feet make a triangle with an edge through the
        #           body centre, and changing a foot's load also changes the
        #           FRICTION available there. Press lighter to correct a lean
        #           and that foot starts to slide, which is a yaw. The
        #           mechanism is sound and real quadrupeds use it; this gait is
        #           not the place it pays off, and it is left off with the
        #           other three.
        p("balance_mode", "force")
        # Fractional change in a foot's share of the body weight per radian of
        # lean. 1.0 would mean a foot on the low side carrying double at one
        # radian; the clamp below is what actually bounds it.
        p("balance_force_kp", 2.5)
        p("balance_force_kd", 0.25)
        # Hard bounds on the share, as a multiple of the even split. Below ~0.3
        # a foot is close to leaving the ground, which loses its friction and
        # with it any ability to steer; above ~1.8 it is carrying most of the
        # robot on one leg.
        p("balance_force_lo", 0.35)
        p("balance_force_hi", 1.75)
        p("balance_kp_roll", 0.12)
        p("balance_kd_roll", 0.010)
        p("balance_kp_pitch", 0.12)
        p("balance_kd_pitch", 0.010)
        p("balance_limit", 0.06)    # m; a hard clamp, so a fall cannot wind it up
        # Filter time constant. Must sit well below stride frequency (0.63 Hz,
        # i.e. 1.6 s per stride) so the per-step rocking is rejected and only a
        # sustained lean gets through.
        p("balance_tau", 2.0)
        p("fall_angle", 0.70)       # rad of roll or pitch that counts as down
        p("fall_debounce", 0.40)    # seconds it must stay past that angle
        p("command_topic", "")      # blank = whatever the control mode implies

        # ------------------------------------------------- impedance control
        # control_mode: "position" commands twelve angles into a stiff joint
        # PID; "impedance" commands twelve TORQUES, computed below.
        #
        # Why this exists. Two separate things were tried against the position
        # interface and both failed the same way: a trot, which needs the two
        # loaded feet of a diagonal to SHARE the body weight, and an attitude
        # controller, which needs a planted leg to YIELD when it is pushed. A
        # joint held at kp 5000 does neither. It holds its angle and exerts
        # whatever force that takes, so commanding a height change is a jack
        # rather than a push: the foot either unloads or digs in, and in both
        # cases it slips instead of gripping. Load sharing and compliance are
        # the same capability, and the capability is force control.
        #
        # The law, per joint:
        #
        #   tau = kp*(q_des - q) + kd*(qd_des - qd) + tau_ff
        #
        # The PD part is a spring and a damper to the commanded angle, i.e. the
        # leg behaves like a real limb: push it and it gives, by an amount set
        # by kp. The feedforward is what actually holds the robot up -
        #
        #   planted: the leg's own gravity, PLUS its share of the body weight,
        #            turned into joint torque through -J^T f. The share is
        #            body_weight / (feet on the ground), so in a trot the two
        #            loaded feet are each TOLD to take half, which is the load
        #            sharing that position control could not express.
        #   swinging: the leg's own gravity only. It is carrying nothing.
        #
        # - and because the feedforward carries the load, kp can be small
        # enough to be compliant without the robot sagging. That is the whole
        # trick: stiffness and load capacity are decoupled.
        p("control_mode", "position")
        # Nm per radian of error.
        # These were measured, not reasoned. One 36 s forward crawl each, in
        # office.world, same as every other figure here:
        #
        #   kp hip/thigh/calf   travel   |err| calf   falls
        #   400 / 220 / 220     1.23 m     0.143        0
        #   800 / 600 / 600     2.57 m     0.048        0
        #  1600 /1200 /1200     0.28 m       -          1
        #
        # (hip 180 was also tried; it never got through bring-up, so it has no
        # row.) One run each, in a room with a wall near x = 2.4 m, so read the
        # travel as rough. The middle row is where it sits. Both ends fail for the reason
        # this whole exercise is about. Too soft and the leg cannot track its
        # own swing - the calf's natural frequency at kp 220 is 36 rad/s, a
        # 0.17 s period against a 0.24 s swing, so it is still catching up when
        # the foot is due to land, and a foot 5 cm from where the gait thinks
        # it is does not push the body the distance the gait thinks it does.
        # Too stiff and it is a position controller again: the leg stops
        # yielding, a planted foot gets jacked instead of loaded, and it went
        # over.
        #
        # 600 Nm/rad is still only 12% of the position interface's kp of 5000,
        # so the leg is genuinely compliant - it is just no longer slower than
        # its own gait.
        #
        # The hip gets more, and not because it carries more. Its joint has
        # 32 Nm of dry friction in const.xacro - deliberately, to stop a limp
        # robot splaying during bring-up - and dry friction is a DEAD BAND to a
        # torque controller: below it the joint does not move at all. The
        # stance feedforward is 22.6 Nm, so at kp 180 the hip needed 0.05 rad
        # of error before it broke free, and the body sway, which is the only
        # thing that uses hip roll, barely happened.
        p("imp_kp_hip", 800.0)
        p("imp_kp_thigh", 600.0)
        p("imp_kp_calf", 600.0)
        # Nm per radian/second, set near critical for each joint's own load
        # rather than picked round: kd = 2*zeta*sqrt(kp*I) at zeta 0.7. The
        # calf and foot about the knee are roughly 0.17 kg.m^2, the whole leg
        # about the thigh and roll axes roughly 0.7.
        #
        # These were 8/9/8, from the same reasoning done against kp 220. Left
        # at those while kp went up they would have put the legs at zeta 0.25
        # and let them ring at every touchdown.
        p("imp_kd_hip", 25.0)
        p("imp_kd_thigh", 25.0)
        p("imp_kd_calf", 14.0)
        # Torque ceilings. These must not exceed the <limit effort> on the
        # joint in leg.xacro, or the controller commands a torque the physics
        # engine silently truncates and the law no longer describes what the
        # robot is doing: hip and thigh are hip_effort 200, the calf is
        # knee_effort 320.
        p("imp_tau_hip", 200.0)
        p("imp_tau_thigh", 200.0)
        p("imp_tau_calf", 320.0)
        # Fraction of each joint's dry friction (JOINT_FRIC) added as torque in
        # the direction the joint is meant to move. By gait, see IMP_FRIC.
        p("imp_fric", IMP_FRIC.get(gait, 0.0))
        # Weight the feedforward carries, in newtons. Trimming this is the
        # first thing to try if the robot rides low or bounces: it is the only
        # term holding the body up, so 10% low is 10% of a sag.
        p("imp_weight", BODY_WEIGHT)
        # Split the weight by force AND moment balance (see foot_loads) rather
        # than equally between the feet that are down. OFF: on an open floor,
        # three 36 s walks each, the equal split went further (4.53-4.69 m
        # against 3.98-4.04) and pitched less (peak 0.06-0.08 rad against
        # 0.08-0.13). Balanced was steadier only in yaw rate.
        p("imp_distribute", False)
        # Filter on the differenced desired joint velocity. The commanded
        # angles are C2 continuous now, so differencing them is well behaved,
        # but dt comes from a sim clock that stutters and the quotient is
        # noisy at the tick level. 20 ms is far below the swing (240 ms).
        p("imp_vel_tau", 0.02)
        # Seconds between tracking reports; 0 is off. Worth having because the
        # one number that explains a torque-controlled gait is how far the
        # joints are from where they were told to be. A position controller at
        # kp 5000 tracks to 0.016 rad and the commanded foot path is very
        # nearly the real one; at kp 220 it is not, and a stance foot that lags
        # its command does not push the body the distance the gait thinks it
        # does. Travel falling short is almost always visible here first.
        p("imp_report", 0.0)

        g = lambda k: self.get_parameter(k).value
        self.h = g("body_height")

        self.gait = g("gait")
        if self.gait not in PHASE_OFFSET:
            raise RuntimeError("gait must be one of %s, not %r"
                               % (sorted(PHASE_OFFSET), self.gait))
        self.offset = PHASE_OFFSET[self.gait]
        self.step_h = g("step_height") or STEP_HEIGHT[self.gait]
        self.T = g("gait_period") or PERIOD[self.gait]
        self.duty = g("duty") or DUTY[self.gait]
        if self.gait == "trot" and g("control_mode") != "impedance":
            self.get_logger().warn(
                "the trot barely travels on position-controlled legs - use "
                "legs_controller:=effort, or gait.gait:=crawl")
        self.t_swing = (1.0 - self.duty) * self.T
        self.balance = bool(g("balance"))
        self.bal_mode = g("balance_mode")
        if self.bal_mode not in ("shift", "force"):
            raise RuntimeError("balance_mode must be 'shift' or 'force', "
                               "not %r" % self.bal_mode)
        self.bal_f_kp = g("balance_force_kp")
        self.bal_f_kd = g("balance_force_kd")
        self.bal_f_lo = g("balance_force_lo")
        self.bal_f_hi = g("balance_force_hi")
        self.bal_kp = (g("balance_kp_roll"), g("balance_kp_pitch"))
        self.bal_kd = (g("balance_kd_roll"), g("balance_kd_pitch"))
        self.bal_lim = g("balance_limit")
        self.att_tau = g("balance_tau")
        self.slip = g("slip_comp")
        self.sway = (g("sway_x"), g("sway_y"))
        self.cmd_tau = (g("cmd_tau")
                        if g("control_mode") == "impedance" else 0.0)
        self.smooth = [0.0, 0.0, 0.0]
        self.turn_slip = (g("turn_slip")
                          if g("control_mode") == "impedance" else 0.0)
        self.stance_w = g("stance_width")
        self.rate = g("rate")
        self.stand_time = g("stand_time")
        self.max_v = (g("max_vx"), g("max_vy"), g("max_wz"))
        self.acc = (g("accel_lin"), g("accel_ang"))
        self.cmd_timeout = g("cmd_timeout")

        self.mode = g("control_mode")
        if self.mode not in LEG_CONTROLLERS:
            raise RuntimeError("control_mode must be one of %s, not %r"
                               % (sorted(LEG_CONTROLLERS), self.mode))
        self.leg_ctrl = LEG_CONTROLLERS[self.mode]
        self.imp_kp = (g("imp_kp_hip"), g("imp_kp_thigh"), g("imp_kp_calf"))
        self.imp_kd = (g("imp_kd_hip"), g("imp_kd_thigh"), g("imp_kd_calf"))
        self.tau_lim = (g("imp_tau_hip"), g("imp_tau_thigh"), g("imp_tau_calf"))
        self.imp_weight = g("imp_weight")
        self.fric = [g("imp_fric") * f for f in JOINT_FRIC]
        self.qd_tau = g("imp_vel_tau")
        self.distribute = bool(g("imp_distribute"))
        self.load_w = {name: 1.0 for name, _, _ in LEGS}
        self.hold_q = None                # latched pose, held until we start
        self.active_t = None              # when the leg controller came up
        # Body weight the feedforward carries NOW: zero until the robot
        # stands up, ramped in with the ease. gazebo.launch.py keeps gravity
        # near zero until the legs are held; pushing with 666 N against that
        # threw the robot 0.3-0.4 m and landed one on its side.
        self.carry = 0.0
        self.imp_report = g("imp_report")
        self.rep_t = None
        self.rep_err = [0.0] * len(JOINTS)     # accumulated |q_des - q|
        self.rep_tau = [0.0] * len(JOINTS)     # accumulated |tau|
        self.rep_n = 0

        # "force" redistributes load between the feet, and only the torque law
        # can do that - under position control the command IS an angle and the
        # contact decides the force. Silently doing nothing would be the worst
        # outcome: balance:=true would be accepted, the loop would never run,
        # and the run would read as "the balance controller made no
        # difference" when in fact it was never applied.
        if self.mode != "impedance" and self.bal_mode == "force":
            if self.balance:
                self.get_logger().warn(
                    "balance_mode 'force' needs control_mode 'impedance' - "
                    "position control cannot set a foot's load. Falling back "
                    "to 'shift'.")
            self.bal_mode = "shift"

        check_ik(self.get_logger().info)
        if self.mode == "impedance":
            check_jacobian(self.get_logger().info)

        # Neutral foot positions, pushed OUT from under the thigh axis by
        # stance_width.
        #
        # Directly underneath - stance_width 0 - the feet are only
        # 2*(0.072+0.11) = 0.364 m apart, carrying a body 0.38 m tall. That is
        # a tall narrow thing, and roll is the axis it has least margin on: it
        # walked straight lines happily and then tipped to 48 degrees turning
        # into a doorway, with nothing in its way. Standing the feet 0.07 m
        # further out each side widens the base to 0.504 m, nearly 40% more,
        # for 0.18 rad of hip roll - well inside the +-0.87 rad limit, and a
        # posture real quadrupeds adopt for exactly this reason.
        self.nominal = {}
        for name, sx, sy in LEGS:
            self.nominal[name] = (sx * HIP_X,
                                  sy * (HIP_Y + ABAD_Y + self.stance_w),
                                  -self.h)

        # The stance pose those neutral positions correspond to. Computed,
        # not hard-coded, so it cannot drift away from body_height.
        self.stance = {}
        for name, sx, sy in LEGS:
            x, y, z = self.nominal[name]
            q = leg_ik(x, y, z, sx, sy)
            if q is None:
                self.get_logger().error(
                    f"body_height {self.h:.3f} is out of reach for {name}. "
                    f"Max is about {(THIGH_L + CALF_L) - 0.02:.3f}.")
                raise SystemExit(1)
            self.stance[name] = q

        self.cmd = [0.0, 0.0, 0.0]        # what was asked for
        self.vel = [0.0, 0.0, 0.0]        # what we are actually using
        self.last_cmd_time = None
        self.phase = 0.0
        self.start = None
        self.first_tick = None
        self.last_tick = None

        # Is the leg controller actually running yet? See the long note in
        # tick() - the answer decides whether the robot stands up or is
        # thrown across the room.
        self.fall_angle = g("fall_angle")
        self.fall_debounce = g("fall_debounce")
        self.tilt = 0.0                   # worst of |roll|, |pitch|, from IMU
        self.roll = self.pitch = 0.0
        self.roll_rate = self.pitch_rate = 0.0
        self.roll_f = self.pitch_f = 0.0   # low-passed, for the balance loop
        self.att_t = None
        self.tilt_since = None            # when it first went past fall_angle
        self.fallen = False

        self.leg_active = False
        self.cm_future = None
        self.cm_last_poll = None
        self.cm_client = self.create_client(
            ListControllers, "/controller_manager/list_controllers")
        self.js_wait = g("js_wait")
        self.ctrl_wait = g("ctrl_wait")
        self.q_start = None               # joint angles when we took over
        self.joint_pos = {}
        self.joint_vel = {}

        # Which feet are on the ground THIS tick. The impedance feedforward
        # divides the body weight between them, so it has to be the real
        # count: four while standing or easing up, three in a crawl's swing,
        # two in a trot's. Assume all four until the gait says otherwise.
        self.planted = {name: True for name, _, _ in LEGS}
        self.q_des_prev = None
        self.qd_des_f = [0.0] * len(JOINTS)
        self.dt = 1.0 / self.rate

        topic = g("command_topic") or ("/%s/commands" % self.leg_ctrl)
        self.pub = self.create_publisher(Float64MultiArray, topic, 10)
        self.create_subscription(Twist, "/cmd_vel", self.on_cmd, 10)
        self.create_subscription(JointState, "/joint_states", self.on_js, 10)
        # Best effort, because the IMU is a sensor stream: a late attitude
        # reading is worth nothing and must not queue up behind the gait.
        self.create_subscription(Imu, "/imu/data", self.on_imu,
                                 qos_profile_sensor_data)
        self.create_timer(1.0 / self.rate, self.tick)

        self.get_logger().info(
            f"{self.gait} ready: body {self.h:.2f} m, step {self.step_h:.2f} m, "
            f"period {self.T:.2f} s, duty {self.duty:.2f}, "
            f"max {self.max_v[0]:.2f} m/s")
        self.get_logger().info(
            f"{self.mode} control -> {self.leg_ctrl} on {topic}"
            + (f", kp {self.imp_kp}, kd {self.imp_kd}, "
               f"carrying {self.imp_weight:.0f} N"
               if self.mode == "impedance" else ""))

    # ------------------------------------------------------------ callbacks
    def on_cmd(self, m):
        self.cmd = [clamp(m.linear.x, -self.max_v[0], self.max_v[0]),
                    clamp(m.linear.y, -self.max_v[1], self.max_v[1]),
                    clamp(m.angular.z, -self.max_v[2], self.max_v[2])]
        self.last_cmd_time = self.get_clock().now()

    def on_imu(self, m):
        """Track how far off level the body is, from the trunk IMU."""
        q = m.orientation
        # roll and pitch straight from the quaternion; yaw is not needed
        sinr = 2.0 * (q.w * q.x + q.y * q.z)
        cosr = 1.0 - 2.0 * (q.x * q.x + q.y * q.y)
        roll = math.atan2(sinr, cosr)
        sinp = 2.0 * (q.w * q.y - q.z * q.x)
        pitch = math.asin(clamp(sinp, -1.0, 1.0))
        self.tilt = max(abs(roll), abs(pitch))
        # Kept for the balance controller. The rates come straight off the
        # gyro rather than being differenced from these angles: differencing
        # a 100 Hz angle signal to drive a D term is a noise amplifier, and
        # the IMU already measures the rate directly.
        self.roll, self.pitch = roll, pitch
        self.roll_rate = m.angular_velocity.x
        self.pitch_rate = m.angular_velocity.y

        # Low-passed attitude, which is what the balance controller acts on.
        #
        # A walking crawl rocks the body every stride, by design: the sway
        # shifts weight off each foot before lifting it, and feet land and
        # load one at a time. That rocking is at stride frequency, 0.63 Hz
        # here, and it is NOT an error - it is the gait working. A controller
        # fed raw attitude cannot tell it apart from a real lean and spends
        # all its authority fighting the gait, which is how an earlier version
        # of this tore itself apart at a peak roll rate of 14.7 rad/s.
        #
        # What actually precedes a fall is the slow component: a lean that
        # does not come back, growing over several strides. A filter well
        # below stride frequency passes that and rejects the rocking, so the
        # controller can carry a useful gain without arguing with the gait.
        if self.att_t is None:
            self.att_t = self.get_clock().now()
            self.roll_f, self.pitch_f = roll, pitch
            return
        now = self.get_clock().now()
        dt = (now - self.att_t).nanoseconds * 1e-9
        self.att_t = now
        if dt <= 0.0 or dt > 0.5:
            return
        a = dt / (self.att_tau + dt)
        self.roll_f += a * (roll - self.roll_f)
        self.pitch_f += a * (pitch - self.pitch_f)

    def on_js(self, m):
        for n, q in zip(m.name, m.position):
            self.joint_pos[n] = q
        # The impedance controller's damping term needs these. They come from
        # the broadcaster rather than being differenced here: differencing a
        # position at 200 Hz to feed a kd of 8 Nm.s/rad is a torque noise
        # generator, and the joint already reports its own velocity.
        for n, v in zip(m.name, m.velocity):
            self.joint_vel[n] = v

    # ----------------------------------------------------------------- loop
    def _swing(self, u, f):
        """Horizontal swing displacement, u in [0,1], f the ground speed.

        THE POINT OF THIS IS THE END VELOCITIES, not the shape.

        A planted foot travels backwards at exactly f, because that is what
        makes the body travel forwards at -f. The swing has to put it back out
        in front, over a much shorter time: at duty 0.85 the stance lasts 1.36 s
        and the swing 0.24 s, so a straight-line swing covers the same ground
        5.7x faster, in the opposite direction. The foot's velocity therefore
        JUMPED from f to -5.7f at lift-off and back at touchdown - a reversal
        of about 1.2 m/s at walking speed, twice per leg per cycle, eight times
        a cycle in total. That is the lurching: the leg snaps backwards the
        instant it lands, the foot scuffs or catches, and the impulse goes into
        the body.

        So this is a quintic with the stance velocity imposed at BOTH ends, and
        zero acceleration there too. The foot is already travelling backwards
        at exactly ground speed when it touches down, so touchdown transfers no
        momentum - there is nothing to scuff against. Position, velocity and
        acceleration are all continuous across both handovers.

            A(0) = 0        A'(0) = v       A''(0) = 0
            A(1) = d        A'(1) = v       A''(1) = 0

        with v = f*t_swing and d = -f*t_stance, which solves to

            A(u) = v*u + (d - v)*(10u^3 - 15u^4 + 6u^5)

        the second term being the usual smoothstep, carrying whatever distance
        the matched-velocity term does not.
        """
        v = f * self.t_swing
        return v * u + (-f * self.duty * self.T - v) * (
            u * u * u * (10.0 + u * (-15.0 + 6.0 * u)))

    def _sway_weight(self, ph):
        """How much the body should lean away from a leg at its phase `ph`.

        1.0 while that leg is in the air, tapering to 0 while it is planted.
        The window is deliberately wider than the swing and starts BEFORE it:
        the body has mass, so if the lean began at lift-off the foot would be
        airborne while the robot was still leaning, which is when it tips.
        """
        swing_start = self.duty
        lead = 0.5 * (1.0 - self.duty)       # start leaning this early
        # phase measured from the beginning of the lean, wrapped to [-0.5, 0.5)
        d = (ph - (swing_start - lead)) % 1.0
        window = lead + (1.0 - self.duty) + lead
        if d > window:
            return 0.0
        return 0.5 - 0.5 * math.cos(2.0 * math.pi * d / window)

    def _hold_command(self):
        """The 12 angles that mean "stay where you are".

        Measured joints when the broadcaster is up, otherwise the pose the
        model was inserted in. Either way the command matches the robot, so
        whenever the controller activates it applies almost no error.
        """
        if len(self.joint_pos) >= len(JOINTS):
            return [self.joint_pos[j] for j in JOINTS]
        return [v for _ in LEGS
                for v in (SPAWN_ROLL, SPAWN_PITCH, SPAWN_KNEE)]

    def _poll_controller_manager(self):
        """Ask, without blocking, whether the leg controller is active yet.

        One request in flight at a time, and NOT more than twice a second.
        Both limits matter:

        It must not block, because this runs from the 200 Hz timer and that
        is the only thread publishing leg commands.

        It must not be fast, because /controller_manager/list_controllers is
        served by the controller manager's own single-threaded executor - the
        same executor the spawners need to load and activate controllers.
        Asking as fast as the futures resolved, which is what this did at
        first, is a few hundred requests a second aimed straight at it, and it
        starved the spawners out: leg_position_controller and arm_controller
        both died with "Could not successfully call service
        /controller_manager/list_controllers after 3 attempts" despite a 120 s
        timeout, and the robot sat on its belly at z = -0.35 with nothing
        driving its legs. Twice a second is plenty; the thing being waited for
        takes seconds.
        """
        now = self.get_clock().now()
        if self.cm_last_poll is not None:
            if (now - self.cm_last_poll).nanoseconds * 1e-9 < 0.5:
                return
        if self.cm_future is not None:
            if not self.cm_future.done():
                return
            try:
                for c in self.cm_future.result().controller:
                    if c.name == self.leg_ctrl and c.state == "active":
                        self.leg_active = True
            except Exception as exc:                 # noqa: BLE001
                self.get_logger().debug("list_controllers failed: %s" % exc)
            self.cm_future = None
            return
        if self.cm_client.service_is_ready():
            self.cm_last_poll = now
            self.cm_future = self.cm_client.call_async(ListControllers.Request())

    def tick(self):
        now = self.get_clock().now()

        # Measure dt instead of assuming the timer is punctual. On sim time
        # it is not: the timer only advances when /clock does, so a 200 Hz
        # timer against a 10 Hz clock fires in bursts with half-second gaps.
        # Integrating the gait phase with a nominal 1/rate under those
        # conditions makes the robot think it has taken a step when a tenth
        # of one has gone by. The clamp keeps a stall from jumping the phase.
        if self.last_tick is None:
            dt = 1.0 / self.rate
        else:
            dt = (now - self.last_tick).nanoseconds * 1e-9
            dt = clamp(dt, 0.0, 0.05)
        self.last_tick = now
        if dt <= 0.0:
            return
        self.dt = dt        # publish() needs it, to difference the command

        if self.start is None:
            # Where are the legs now? Snapping to the stance from an unknown
            # pose is how you launch a 65 kg robot across the room, so if
            # /joint_states is available, ease from what it reports.
            #
            # Waiting for them matters, and js_wait is long for that reason.
            # There are two ways to get this wrong and they fail in opposite
            # directions:
            #
            #   Publish nothing, and leg_position_controller activates on an
            #   empty commands topic. It is a plain forward controller, so it
            #   drives every joint to zero: all four legs snap straight and
            #   the robot flips onto its back.
            #
            #   Publish the STANCE before knowing where the legs are, and if
            #   the robot has sagged while limp - which it does, in the few
            #   seconds between spawning and the controller activating - then
            #   activation applies a 1 rad error at kp 5000. The legs snap
            #   from collapsed to straight and catapult the robot: measured
            #   leaving the floor at z = 0.6 and tumbling.
            #
            # The safe first command is therefore "stay exactly where you
            # are", which needs /joint_states, which needs the broadcaster
            # active first. gazebo.launch.py orders it that way.
            if self.first_tick is None:
                self.first_tick = now
            have_js = len(self.joint_pos) >= len(JOINTS)
            waited = (now - self.first_tick).nanoseconds * 1e-9

            # Impedance mode also needs measurements before it starts: without
            # them the error term is zero and the torque is open loop.
            blind = self.mode == "impedance" and not have_js
            if (blind or not self.leg_active) and waited < self.ctrl_wait:
                # Nothing is listening yet, but publish anyway, and publish
                # something that matches the robot: the measured joints if the
                # broadcaster is up, otherwise the pose the model was inserted
                # in. Both make the error at activation ~zero.
                #
                # Publishing is not optional. leg_position_controller is a
                # plain forward controller, so activating it on an EMPTY
                # commands topic drives every joint to zero: all four legs
                # snap straight and the robot flips onto its back.
                #
                # Nor is matching the robot. Easing to the stance before
                # anyone is listening means the ease finishes open loop while
                # the legs are still limp and sagging, and the controller then
                # activates onto a finished stance command against a robot
                # well below it - 1.3 m sideways through the air, at kp 5000.
                self._poll_controller_manager()
                self._all_planted()
                hold = self._hold_command()
                if self.mode == "impedance":
                    # LATCH the pose. Re-reading the joints every tick makes
                    # q_des == q, i.e. no stiffness, so between activation and
                    # the ease the robot would stand on feedforward alone.
                    if self.hold_q is None and have_js:
                        self.hold_q = hold
                    hold = self.hold_q or hold
                self.publish(hold)
                return

            if self.mode == "impedance" and self.hold_q is not None:
                # Give gravity time to come on (see zero_g_start in
                # gazebo.launch.py) with the springs alone holding the legs.
                if self.active_t is None:
                    self.active_t = now
                if (now - self.active_t).nanoseconds * 1e-9 < 1.5:
                    self._all_planted()
                    self.publish(self.hold_q)
                    return

            # The controller is listening: ease from where the legs actually
            # are into the gait's stance.
            self.start = now
            # Impedance mode starts from the pose it was already commanding, so
            # the springs do not let go for an instant.
            self.q_start = self.hold_q or self._hold_command()
            if not self.leg_active:
                self.get_logger().warn(
                    "%s still not active after %.0f s - easing anyway"
                    % (self.leg_ctrl, self.ctrl_wait))
            elif have_js:
                self.get_logger().info(
                    "%s active - easing into the stance from measured joints"
                    % self.leg_ctrl)
            else:
                self.get_logger().warn(
                    "%s active but no /joint_states - easing from the spawn "
                    "pose instead" % self.leg_ctrl)

        elapsed = (now - self.start).nanoseconds * 1e-9

        if elapsed < self.stand_time:
            # Ease from wherever the legs were into the stance. Cosine, so it
            # starts and ends at zero velocity.
            a = 0.5 - 0.5 * math.cos(math.pi * elapsed / self.stand_time)
            target = [v for name, _, _ in LEGS for v in self.stance[name]]
            out = [s + (t - s) * a for s, t in zip(self.q_start, target)]
            self.carry = self.imp_weight * a
            self._all_planted()
            self.publish(out)
            return

        self.carry = self.imp_weight

        # Has it fallen over? Then stop walking.
        #
        # Without this the gait carries on regardless, because it is pure open
        # loop - it computes where feet should go in the body frame and never
        # asks which way up the body is. Lying on its side the robot went on
        # stepping and dragged itself 2.5 m across the floor on its flank,
        # still dutifully reporting progress to Nav2, which went on sending
        # velocities. It looks completely wrong, and it is: the legs are
        # paddling, not walking.
        #
        # Debounced, because a single bad IMU sample or a hard foot strike
        # during a normal stride can spike past the threshold for one tick.
        # The threshold itself is well clear of normal walking, which stays
        # inside 0.1 rad of level.
        if self.tilt > self.fall_angle:
            if self.tilt_since is None:
                self.tilt_since = now
            elif ((now - self.tilt_since).nanoseconds * 1e-9
                  > self.fall_debounce) and not self.fallen:
                self.fallen = True
                self.get_logger().error(
                    "FALLEN - tilted %.2f rad off level. Walking stopped; the "
                    "legs are being held still. This robot cannot right "
                    "itself, so restart the simulation to recover."
                    % self.tilt)
        else:
            self.tilt_since = None
            if self.fallen:
                self.fallen = False
                self.get_logger().info("upright again - walking resumed")

        if self.fallen:
            # Hold position rather than going limp. Limp legs on a fallen
            # robot flail as the body settles, and can throw it further.
            self.vel = [0.0, 0.0, 0.0]
            self._all_planted()
            self.publish(self._hold_command())
            return

        # Drop the command if /cmd_vel has gone quiet - a dropped teleop or a
        # crashed planner should stop the robot, not leave it walking away.
        want = list(self.cmd)
        if self.last_cmd_time is not None:
            age = (now - self.last_cmd_time).nanoseconds * 1e-9
            if age > self.cmd_timeout:
                want = [0.0, 0.0, 0.0]

        k = dt / (self.cmd_tau + dt)
        for i in range(3):
            self.smooth[i] += k * (want[i] - self.smooth[i])
            # Let a stop finish, or the tail keeps the legs stepping.
            if want[i] == 0.0 and abs(self.smooth[i]) < 5e-3:
                self.smooth[i] = 0.0
        want = self.smooth

        # Ramp towards it. A step change in commanded velocity becomes a step
        # change in where the feet are put, and the robot trips over itself.
        for i, lim in enumerate((self.acc[0], self.acc[0], self.acc[1])):
            d = want[i] - self.vel[i]
            self.vel[i] += clamp(d, -lim * dt, lim * dt)

        vx, vy, wz = self.vel
        vy = clamp(vy + self.turn_slip * wz, -self.max_v[1], self.max_v[1])
        moving = abs(vx) > 1e-3 or abs(vy) > 1e-3 or abs(wz) > 1e-3

        if moving:
            self.phase = (self.phase + dt / self.T) % 1.0
        else:
            # Settle the cycle at a whole number of steps so all four feet
            # are down when it stops, instead of freezing mid-swing on three.
            if self.phase != 0.0:
                self.phase = (self.phase + dt / self.T) % 1.0
                if self.phase < dt / self.T:
                    self.phase = 0.0

        t_stance = self.duty * self.T

        # Body sway, and without it a crawl is not actually statically stable.
        #
        # Lift one foot of a rectangle and the remaining three make a triangle
        # whose edge runs along the rectangle's diagonal - straight through the
        # body centre. The centre of mass therefore sits exactly ON the edge of
        # the support polygon, with zero margin, and the robot tips towards the
        # raised foot. The fix is the one a real quadruped uses: shift the body
        # away from whichever foot is about to lift, so the CoM is inside the
        # triangle before the foot leaves the ground.
        #
        # The shift is a weighted sum over the legs rather than a switch, so
        # the body glides between positions instead of jerking at each
        # handover. The weight leads the swing - see _sway_weight.
        bx = by = 0.0
        if self.gait in ("crawl", "walk"):
            for name, sx, sy in LEGS:
                w = self._sway_weight((self.phase + self.offset[name]) % 1.0)
                bx -= w * sx * self.sway[0]
                by -= w * sy * self.sway[1]

        # Attitude feedback, and the ONLY feedback anywhere in this gait.
        #
        # THIRD attempt, and the first two are worth recording because they
        # both look right and both made the robot worse.
        #
        # (1) A PD on each foot's HEIGHT - push down on the side that is high.
        # Steadied the body a lot, roll rate rms 0.914 down to 0.358, and cut
        # forward travel from 4.64 m to 1.68 m over the same 36 s while
        # veering 0.56 rad off a straight command.
        #
        # (2) A rigid rotation of all four foot targets by the negative of the
        # measured tilt. Worse: it fell over while still standing still, at a
        # peak roll rate of 14.7 rad/s. Rotating about the body origin swings
        # the feet HORIZONTALLY by roughly body height times angle - 3.8 cm at
        # 0.1 rad - which drags every planted foot sideways. Rotating about the
        # foot plane instead avoids that, but then the correction reduces to
        # exactly case (1) again.
        #
        # The common cause: these legs are position controlled at kp 5000, so
        # a commanded height change is not a gentle push, it is a jack. Any
        # attitude correction routed through the height of a PLANTED foot
        # either unloads that foot or drives it into the floor, and the foot
        # slips instead of gripping. Real quadrupeds do this with force
        # control, where the leg yields; nothing here yields.
        #
        # So this moves the BODY over the feet instead of the feet under the
        # body. Every foot shifts by the same vector, which is not a change in
        # contact at all - it is the trunk translating above a fixed stance,
        # the same mechanism as the sway that is already there, and it puts
        # the centre of mass back inside the support polygon without asking
        # any foot to take a different load. It is low-passed and clamped
        # small, so it arrives as a drift rather than a correction.
        #
        # Everything above is open loop: it works out where feet belong
        # relative to the body and never asks which way up the body is, so
        # disturbances accumulate until the robot goes over.
        #
        # The first attempt closed the loop per foot - a PD on roll and pitch
        # added to each foot's HEIGHT, pushing down on whichever side was
        # high. It steadied the body impressively, roll rate rms 0.914 down to
        # 0.358, and it wrecked the walking: forward travel fell from 4.64 m
        # to 1.68 m over the same 36 s and the robot veered 0.56 rad off a
        # straight command. The reason is that a planted foot is ON something.
        # Moving it up unloads it, moving it down drives it into the floor;
        # either way it slips instead of gripping, and because the four
        # corrections differ the slip is asymmetric, which is a yaw.
        #
        # So the correction is a rigid ROTATION of all four foot targets
        # instead, by the negative of the measured tilt. With the feet planted
        # where they are, asking for the foot set rotated back to level is
        # asking the body to come back to level, and each foot traces a small
        # arc about the body centre rather than being jacked vertically - the
        # contact is preserved, so the traction is too. It applies to swinging
        # feet as well, which is correct: it is a change of frame, not a
        # per-leg nudge, and a swing foot must land in that same frame.
        #
        # The gains are dimensionless here - radians of correction per radian
        # of error - so 1.0 would be deadbeat. Well under that, with rate
        # damping, because the legs are position controlled and the contact is
        # compliant, which together put lag in a loop that must not ring.
        # Lean forward (pitch > 0 is nose down) means the mass has moved
        # forward over the stance, so the body is pulled BACK over it, and
        # correspondingly sideways for roll. BAL_SIGN flips both together, so
        # the direction can be settled by measurement rather than by argument
        # about the handedness of a quaternion.
        if self.balance and self.bal_mode == "shift":
            bx += BAL_SIGN * clamp(self.bal_kp[1] * self.pitch_f
                                   + self.bal_kd[1] * self.pitch_rate,
                                   -self.bal_lim, self.bal_lim)
            by -= BAL_SIGN * clamp(self.bal_kp[0] * self.roll_f
                                   + self.bal_kd[0] * self.roll_rate,
                                   -self.bal_lim, self.bal_lim)

        out = []
        for name, sx, sy in LEGS:
            x0, y0, z0 = self.nominal[name]
            # Moving the body +d means moving every foot -d in the body frame.
            x0 -= bx
            y0 -= by

            # Ground speed under this foot, including the turn: a foot far
            # from centre has to travel further to turn the body.
            fx = -(vx - wz * y0) * self.slip
            fy = -(vy + wz * x0) * self.slip

            ph = (self.phase + self.offset[name]) % 1.0
            if ph < self.duty:                       # planted
                s = ph / self.duty
                x = x0 + fx * t_stance * (s - 0.5)
                y = y0 + fy * t_stance * (s - 0.5)
                z = z0
                planted = True
            else:                                    # swinging
                u = (ph - self.duty) / (1.0 - self.duty)
                x = x0 + fx * t_stance * 0.5 + self._swing(u, fx)
                y = y0 + fy * t_stance * 0.5 + self._swing(u, fy)
                # Cycloid, not a half sine. Both start and end at the ground,
                # but sin(pi*u) has vertical SPEED pi*h/t_swing at touchdown -
                # about 1 m/s here - so the foot does not land, it slams, and
                # the impact travels straight into the body as a lurch. The
                # cycloid's derivative is zero at both ends, so the foot
                # leaves and meets the floor at rest.
                z = z0 + self.step_h * 0.5 * (1.0 - math.cos(2.0 * math.pi * u))
                planted = False

            # The impedance feedforward splits the body weight between the
            # feet that are down, so it needs to know which those are.
            self.planted[name] = planted
            # Take the load off a foot over the last tenth of its stance and
            # put it back over the first tenth, instead of in one tick.
            self.load_w[name] = (clamp(10.0 * min(s, 1.0 - s), 1e-3, 1.0)
                                 if planted else 0.0)

            q = leg_ik(x, y, z, sx, sy)
            if q is None:
                q = self.stance[name]                # unreachable: stand still
            q1, q2, q3 = q
            out += [clamp(q1, ROLL_LO, ROLL_HI),
                    clamp(q2, PITCH_LO, PITCH_HI),
                    clamp(q3, KNEE_LO, KNEE_HI)]

        self.publish(out)

    def _all_planted(self):
        """Declare every foot loaded - for standing, easing up, and falls.

        The gait sets these per leg while walking, and they must not be left
        behind when it stops: a crawl that halts mid-swing would otherwise go
        on telling the feedforward that one leg is airborne, so the other
        three would each carry a third of the robot for as long as it stood
        there, and it would ride high on one corner.
        """
        for name in self.planted:
            self.planted[name] = True
            self.load_w[name] = 1.0

    def _effort_command(self, q_des):
        """Twelve angles -> twelve torques. The impedance law.

            tau = kp*(q_des - q) + kd*(qd_des - qd) + tau_ff

        Each term does a distinct job and it is worth being clear which:

        kp*(q_des - q) is a SPRING to the commanded angle. It is what makes
        the leg compliant: push the robot and the leg gives by (force / kp)
        instead of refusing, so a disturbance moves the body a little rather
        than being fought by a joint that cannot lose. kp is ~3% of the
        position interface's PID gain, which is the entire point.

        kd*(qd_des - qd) damps it. Without this the spring and the leg's own
        inertia ring; qd_des matters as well as qd, because a swinging leg is
        MEANT to be moving and damping it against zero would drag it.

        tau_ff carries the weight, so the spring does not have to. This is why
        kp can be low without the robot sinking: at 220 Nm/rad a knee holding
        40 Nm of load through stiffness alone would sit 0.18 rad low. With the
        load fed forward, the error is whatever the model gets wrong, not
        whatever the load is.

        And the feedforward is where the load SHARING lives. A planted foot is
        assigned body_weight/(feet down) of vertical support and the Jacobian
        turns that into joint torques, so in a trot each of the two loaded feet
        is explicitly told to take half the robot. Position control has no way
        to say that - it can only command an angle and let the contact work out
        the force, which is exactly why the body settled onto one diagonal.
        """
        dt = self.dt

        # Desired joint velocity, differenced from the command. Legitimate now
        # in a way it was not before: _swing made the commanded angles C2
        # continuous, so this quotient is a real velocity rather than the
        # difference of two straight-line segments meeting at a corner.
        if self.q_des_prev is None or dt <= 0.0:
            self.qd_des_f = [0.0] * len(q_des)
        else:
            a = dt / (self.qd_tau + dt)
            for i, (new, old) in enumerate(zip(q_des, self.q_des_prev)):
                self.qd_des_f[i] += a * ((new - old) / dt - self.qd_des_f[i])
        self.q_des_prev = list(q_des)

        # Share of the body weight per planted foot. Never divide by zero: a
        # trot has an instant with no foot nominally down, and a flight phase
        # is not something this gait should be inventing torques for.
        n_down = sum(1 for v in self.planted.values() if v)
        fz = self.carry / n_down if n_down else 0.0
        if self.fallen:
            # On its side the feet are not on anything, so there is no ground
            # reaction to balance. Keep pushing 170 N per foot into thin air
            # and the legs windmill and throw the robot further - the exact
            # failure the fall branch exists to prevent. Gravity compensation
            # alone leaves them holding their pose limply, which is wanted.
            fz = 0.0

        # Attitude feedback through the LOAD, not through the geometry.
        #
        # A share per leg, multiplying its even split of the body weight. The
        # feet do not move: the robot is told to press harder with the ones on
        # the side that is dropping and lighter with the ones on the side that
        # is rising, which is a moment about the body's centre and brings it
        # back to level. Under position control there was no way to express
        # this at all, which is why the three earlier attempts all worked
        # through where the body or the feet were put.
        #
        # sx is +1 at the front and sy is +1 on the left, so a positive roll
        # (left side dropping) wants more force from the sy = +1 feet, and a
        # positive pitch (nose down) wants more from the sx = +1 feet. The
        # shares are renormalised afterwards so the robot is still carrying
        # exactly its own weight - a correction that also changed the total
        # would make the body hop or sink with every lean.
        share = {name: 1.0 for name, _, _ in LEGS}
        if self.balance and self.bal_mode == "force" and not self.fallen:
            r = self.bal_f_kp * self.roll_f + self.bal_f_kd * self.roll_rate
            p_ = self.bal_f_kp * self.pitch_f + self.bal_f_kd * self.pitch_rate
            for name, sx, sy in LEGS:
                share[name] = clamp(1.0 + sy * r + sx * p_,
                                    self.bal_f_lo, self.bal_f_hi)
            tot = sum(share[n] for n, _, _ in LEGS if self.planted[n])
            if tot > 1e-6:
                k = n_down / tot
                for name in share:
                    share[name] *= k

        loads = {name: fz for name, _, _ in LEGS}
        if self.distribute and n_down >= 3 and not self.fallen:
            feet = [leg_fk(*q_des[3 * i:3 * i + 3], sx, sy)[:2]
                    for i, (_, sx, sy) in enumerate(LEGS)]
            f = foot_loads(feet, [self.load_w[n] for n, _, _ in LEGS],
                           self.carry)
            if f is not None:
                loads = {n: v for (n, _, _), v in zip(LEGS, f)}

        tau = []
        for i, (name, sx, sy) in enumerate(LEGS):
            names = JOINTS[3 * i:3 * i + 3]
            qd = q_des[3 * i:3 * i + 3]
            # Default the measured angle to the commanded one, so before
            # /joint_states arrives the error term is zero and only the
            # feedforward is applied - which is the right thing to be doing
            # while nothing is listening anyway.
            qm = [self.joint_pos.get(n, d) for n, d in zip(names, qd)]
            vm = [self.joint_vel.get(n, 0.0) for n in names]

            # Feedforward at the COMMANDED pose, not the measured one. The
            # measured pose would put the state estimate inside the loop and
            # give the contact a path to modulate its own support force.
            ff = list(leg_gravity(qd[0], qd[1], qd[2], sy))
            if self.planted[name]:
                _, _, jz = leg_jacobian(qd[0], qd[1], qd[2], sy)
                # The ground pushes UP on the foot with fz, so the actuator
                # must supply -J^T f to hold against it.
                f_leg = loads[name] * share[name]
                for k in range(3):
                    ff[k] -= jz[k] * f_leg

            for k in range(3):
                t = (self.imp_kp[k] * (qd[k] - qm[k])
                     + self.imp_kd[k] * (self.qd_des_f[3 * i + k] - vm[k])
                     + self.fric[k] * math.tanh(self.qd_des_f[3 * i + k] / 0.1)
                     + ff[k])
                t = clamp(t, -self.tau_lim[k], self.tau_lim[k])
                tau.append(t)
                if self.imp_report > 0.0:
                    self.rep_err[3 * i + k] += abs(qd[k] - qm[k])
                    self.rep_tau[3 * i + k] += abs(t)

        if self.imp_report > 0.0:
            self.rep_n += 1
            now = self.get_clock().now()
            if self.rep_t is None:
                self.rep_t = now
            elif ((now - self.rep_t).nanoseconds * 1e-9 > self.imp_report
                  and self.rep_n):
                n = float(self.rep_n)
                # Averaged over the three joints of a kind, across all four
                # legs, because the question is what the JOINT TYPE is doing -
                # a hip fighting its stiction and a knee carrying the robot
                # fail differently and want different gains.
                e = [sum(self.rep_err[j] for j in range(k, 12, 3)) / (4 * n)
                     for k in range(3)]
                tq = [sum(self.rep_tau[j] for j in range(k, 12, 3)) / (4 * n)
                      for k in range(3)]
                self.get_logger().info(
                    "tracking |err| rad  hip %.4f thigh %.4f calf %.4f   "
                    "|tau| Nm  hip %.1f thigh %.1f calf %.1f" %
                    (e[0], e[1], e[2], tq[0], tq[1], tq[2]))
                self.rep_t = now
                self.rep_err = [0.0] * len(JOINTS)
                self.rep_tau = [0.0] * len(JOINTS)
                self.rep_n = 0
        return tau

    def publish(self, q):
        m = Float64MultiArray()
        if self.mode == "impedance":
            m.data = [float(v) for v in self._effort_command(q)]
        else:
            m.data = [float(v) for v in q]
        self.pub.publish(m)


def main():
    rclpy.init(args=sys.argv)
    try:
        rclpy.spin(GaitController())
    except KeyboardInterrupt:
        pass
    finally:
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
