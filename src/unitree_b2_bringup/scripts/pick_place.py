#!/usr/bin/env python3
"""
pick_place.py - go to a goal, pick up what the camera sees there, and put it
down at the next goal.

It follows Nav2 rather than replacing it. Each time a navigation goal is
REACHED, whoever sent it (RViz's "2D Goal Pose" button, a script, or this node
with auto:=true):

  hand empty  -> look for the red object. If it is there, walk up beside it,
                 grab it, and fold the arm away with it.
  hand full   -> look for the green table. If it is there, walk up beside it
                 and put the object down.
  neither     -> do nothing and wait for the next goal.

Why BESIDE and not in front: the arm stands on the rear deck, so straight ahead
it reaches barely 12 cm past the nose. To the side it has the room it needs.

The last metre is driven here, not by Nav2, which only promises to stop within
25 cm. The arm needs about 5.
"""

import math
import sys
import threading
import time

import cv2
import numpy as np
import rclpy
from action_msgs.msg import GoalStatus, GoalStatusArray
from geometry_msgs.msg import Twist
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import OccupancyGrid
from rclpy.action import ActionClient
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image, JointState
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from visualization_msgs.msg import MarkerArray

# ---------------------------------------------------------------- the arm
# These MUST match const.xacro.
ARM_X = -0.175                    # base_link -> arm, along X
SHOULDER_Z = 0.030 + 0.0585 + 0.045           # arm_mount -> J2
UPPER, FORE = 0.350, 0.218
HAND = 0.070 + 0.0492 + 0.035 + 0.058         # J4 -> tool centre point
J2 = (0.0, 3.14)
J3 = (-2.88, 0.0)
J4 = (-1.52, 1.52)
HOME = [0.0, 1.45, -2.55, 1.10, 0.0, 0.0]     # stowed over the trunk
# Carrying is not HOME: the hand stays level, so the object stays upright, and
# it is gripped a little above its middle, so its weight hangs below the jaws.
CARRY = [0.0, 1.35, -1.29, 1.51, 0.0, 0.0]
ABOVE_MIDDLE = 0.030
ARM = ["arm_joint%d" % i for i in range(1, 7)]
JAWS = ["arm_jaw_left_joint", "arm_jaw_right_joint"]
JAW_OPEN = 0.032                  # metres each jaw slides out
JAW_HELD = 0.004                  # still this far apart when shut = holding

# The upper arm may not lean past this, or it goes through the deck's edge:
# at 2.10 rad it passes 3 cm above it.
LEAN_MAX = 2.10

REACH = 0.71                      # object to arm axis, the middle of its range
LIFT = 0.10
PRESS = 0.018                     # how far below touching to aim, metres
STAY = 0.055                      # close enough to the parking spot, metres


def ik(r, z, prefer=math.pi / 2):
    """(j2, j3, j4) putting the tool point r out and z above the shoulder.

    The hand's own angle is free, within reason: it is searched outwards from
    level. Returns (joints, hand angle), or None if out of reach.
    """
    for k in range(0, 61):
        phi = prefer + (k + 1) // 2 * 0.02 * (1 if k % 2 else -1)
        wr, wz = r - HAND * math.sin(phi), z - HAND * math.cos(phi)
        d = math.hypot(wr, wz)
        if not abs(UPPER - FORE) < d < UPPER + FORE - 0.002:
            continue
        c = (UPPER ** 2 + d * d - FORE ** 2) / (2 * UPPER * d)
        a = math.atan2(wr, wz) + math.acos(max(-1.0, min(1.0, c)))
        b = math.atan2(wr - UPPER * math.sin(a), wz - UPPER * math.cos(a))
        q = (a, b - a, phi - b)
        if (J2[0] <= a <= min(J2[1], LEAN_MAX) and J3[0] <= q[1] <= J3[1]
                and J4[0] <= q[2] <= J4[1]):
            return list(q), phi
    return None


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def clamp(v, lo, hi):
    return max(lo, min(hi, v))


def rotation(q):
    x, y, z, w = q.x, q.y, q.z, q.w
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


class Failed(Exception):
    """A step did not work out; the message says which and why."""


class PickPlace(Node):

    def __init__(self):
        super().__init__("pick_place")
        self.declare_parameter("auto", False)
        # x, y, heading in the map frame: a spot facing the thing, 1-2 m off
        self.declare_parameter("pick_goal", [-0.6, 0.6, 1.57])
        self.declare_parameter("place_goal", [0.7, -0.7, -1.57])
        self.auto = self.get_parameter("auto").value

        self.tf = Buffer()
        self.tfl = TransformListener(self.tf, self)
        self.dets = {"object": [], "place": []}
        self.joints = {}
        self.grid = None
        self.arrived = None               # id of the goal just reached
        self.known = set()
        self.holding = None               # what is in the hand, see grab()

        self.cmd = self.create_publisher(Twist, "/cmd_vel", 5)
        self.arm = self.create_publisher(
            JointTrajectory, "/arm_controller/joint_trajectory", 5)
        self.jaw = self.create_publisher(
            JointTrajectory, "/gripper_controller/joint_trajectory", 5)
        self.say_pub = self.create_publisher(
            String, "/pick_place/status",
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_subscription(MarkerArray, "/detections", self.on_det, 5)
        self.create_subscription(JointState, "/joint_states", self.on_js, 20)
        self.create_subscription(OccupancyGrid, "/local_costmap/costmap",
                                 self.on_grid, 2)
        self.create_subscription(
            GoalStatusArray, "/navigate_to_pose/_action/status", self.on_status,
            QoSProfile(depth=5, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.side_img, self.side_k = {}, {}
        for s in ("left", "right"):
            ns = "/%s_camera/%s_camera/" % (s, s)
            self.create_subscription(
                Image, ns + "image_raw",
                lambda m, s=s: self.side_img.__setitem__(s, m), qos_profile_sensor_data)
            self.create_subscription(
                CameraInfo, ns + "camera_info",
                lambda m, s=s: self.side_k.__setitem__(s, m.k), qos_profile_sensor_data)
        self.nav = ActionClient(self, NavigateToPose, "/navigate_to_pose")

    # ------------------------------------------------------------ inputs
    def on_js(self, m):
        self.joints = dict(zip(m.name, m.position))

    def on_grid(self, m):
        self.grid = m

    def on_det(self, m):
        for d in m.markers:
            t = Time.from_msg(d.header.stamp).nanoseconds * 1e-9
            p = d.pose.position
            q = self.dets.setdefault(d.ns, [])
            q.append((t, p.x, p.y, p.z, d.scale.x, d.scale.z))
            del q[:-60]

    def on_status(self, m):
        for s in m.status_list:
            i = bytes(s.goal_info.goal_id.uuid)
            if s.status == GoalStatus.STATUS_SUCCEEDED and i not in self.known:
                self.known.add(i)
                self.arrived = i

    # ------------------------------------------------------------ helpers
    def say(self, text):
        self.get_logger().info(text)
        self.say_pub.publish(String(data=text))

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def wait(self, seconds):
        """Sleep in simulated time."""
        end = self.now() + seconds
        while rclpy.ok() and self.now() < end:
            time.sleep(0.01)

    def look_up(self, parent, child):
        for _ in range(100):
            try:
                t = self.tf.lookup_transform(parent, child, Time()).transform
                return rotation(t.rotation), np.array(
                    [t.translation.x, t.translation.y, t.translation.z])
            except TransformException:
                time.sleep(0.05)
        raise Failed("no transform %s -> %s" % (parent, child))

    def pose(self):
        r, p = self.look_up("odom", "base_footprint")
        return p[0], p[1], math.atan2(r[1, 0], r[0, 0])

    def seen(self, kind, age, least):
        """Median of the last `age` seconds of sightings, or None."""
        t = self.now() - age
        got = [d[1:] for d in list(self.dets.get(kind, [])) if d[0] > t]
        return np.median(np.array(got), 0) if len(got) >= least else None

    # ------------------------------------------------------------ walking
    def blocked(self, x0, y0, x1, y1, yaw):
        """Would the robot's outline cross a marked cell on this straight line?"""
        g = self.grid
        if g is None:
            return False
        a = np.array(g.data, np.int16).reshape(g.info.height, g.info.width)
        u, v = np.meshgrid(np.linspace(-0.47, 0.50, 21), np.linspace(-0.27, 0.27, 12))
        n = max(2, int(math.hypot(x1 - x0, y1 - y0) / 0.05))
        c, s = math.cos(yaw), math.sin(yaw)
        for t in np.linspace(0, 1, n):
            x = x0 + t * (x1 - x0) + u * c - v * s
            y = y0 + t * (y1 - y0) + u * s + v * c
            i = ((x - g.info.origin.position.x) / g.info.resolution).astype(int)
            j = ((y - g.info.origin.position.y) / g.info.resolution).astype(int)
            ok = (i >= 0) & (j >= 0) & (i < g.info.width) & (j < g.info.height)
            if (a[j[ok], i[ok]] == 100).any():
                return True
        return False

    def drive(self, vx=0.0, vy=0.0, wz=0.0):
        m = Twist()
        m.linear.x, m.linear.y, m.angular.z = float(vx), float(vy), float(wz)
        self.cmd.publish(m)

    def go_to(self, goal, update=None, limit=60.0):
        """Walk to (x, y, yaw) in odom: turn first, then walk there in a line.

        The legs swallow small commands, so each axis has a minimum below which
        nothing is sent - otherwise the last centimetres take for ever.
        """
        end = self.now() + limit
        turning = True
        calm = 0
        while rclpy.ok():
            if update is not None:
                goal = update(goal)
            x, y, yaw = self.pose()
            c, s = math.cos(yaw), math.sin(yaw)
            dx, dy = goal[0] - x, goal[1] - y
            ex, ey, ew = c * dx + s * dy, -s * dx + c * dy, wrap(goal[2] - yaw)
            if turning and abs(ew) < 0.10:
                turning = False
            if self.now() > end and max(abs(ex), abs(ey)) > STAY:
                self.drive()
                raise Failed("could not walk the last metre in %.0f s" % limit)
            # The body sways about 3 cm as it steps, so once inside it has to
            # leave by more than that before the legs start again. The arm
            # makes up the difference.
            near = STAY if calm else 0.035
            if ((abs(ex) < near and abs(ey) < near and abs(ew) < 2 * near)
                    or self.now() > end):
                self.drive()
                calm += 1
                if calm > 30:                   # 1.5 s inside: stopped there
                    return
                self.wait(0.05)
                continue
            calm = 0

            def push(e, gain, least, most, dead):
                if abs(e) < dead:
                    return 0.0
                return math.copysign(clamp(abs(e) * gain, least, most), e)

            wz = push(ew, 1.2, 0.08, 0.30, 0.03)
            vx = vy = 0.0
            if not turning:
                vx = push(ex, 0.8, 0.05, 0.18, 0.015)
                vy = push(ey, 0.8, 0.04, 0.08, 0.015)
            self.drive(vx, vy, wz)
            self.wait(0.05)

    def turn_to(self, heading):
        end = self.now() + 25.0
        while rclpy.ok() and self.now() < end:
            e = wrap(heading - self.pose()[2])
            if abs(e) < 0.08:
                break
            self.drive(wz=math.copysign(clamp(1.2 * abs(e), 0.10, 0.30), e))
            self.wait(0.05)
        self.drive()
        self.wait(1.0)

    def look(self, kind):
        """Find it: straight ahead, where it was last seen, then left and right.

        Nav2 may stop 17 degrees off the heading it was given, which is enough
        to leave something 1.5 m away outside the picture.
        """
        for _ in range(4):
            got = self.seen(kind, 2.0, 3)
            if got is not None:
                return got
            self.wait(0.5)
        x, y, yaw = self.pose()
        old = self.seen(kind, 60.0, 3)
        turns = [yaw + 0.7, yaw - 0.7]
        if old is not None and math.hypot(old[0] - x, old[1] - y) < 2.5:
            turns.insert(0, math.atan2(old[1] - y, old[0] - x))
        self.say("no %s in view, looking around" % kind)
        for heading in turns:
            self.turn_to(heading)
            for _ in range(6):
                got = self.seen(kind, 2.0, 3)
                if got is not None:
                    return got
                self.wait(0.5)
        return None

    def walk_beside(self, kind):
        """Stop with the thing beside the arm. Returns where it is."""
        got = self.look(kind)
        if got is None:
            return None
        self.say("camera sees the %s at (%.2f, %.2f), %.2f m high, %.0f mm wide"
                 % (kind, got[0], got[1], got[2], got[3] * 1000))
        x, y, yaw = self.pose()
        d = math.hypot(got[0] - x, got[1] - y)
        if d < 1.0:
            # Too close to walk past it in a straight line: back off first.
            back = 1.2 - d
            self.go_to((x - back * math.cos(yaw), y - back * math.sin(yaw), yaw))
            x, y, yaw = self.pose()

        # Head so that a straight line passes the thing at the arm's reach,
        # with it on the left or on the right, whichever needs less turning
        # and is clear.
        def stop_at(p, heading, side):
            c, s = math.cos(heading), math.sin(heading)
            return (p[0] - c * ARM_X + s * side * REACH,
                    p[1] - s * ARM_X - c * side * REACH, heading)

        options = []
        d = math.hypot(got[0] - x, got[1] - y)
        toward = math.atan2(got[1] - y, got[0] - x)
        for side in (1, -1):
            heading = wrap(toward - side * math.asin(clamp(REACH / d, -1, 1)))
            stop = stop_at(got, heading, side)
            if not self.blocked(x, y, stop[0], stop[1], heading):
                options.append((abs(wrap(heading - yaw)), side, stop))
        if not options:
            raise Failed("no clear way to walk up beside the %s" % kind)
        _, side, stop = min(options)
        self.say("walking up beside it, %s on my %s"
                 % (kind, "left" if side > 0 else "right"))

        best = [got]

        def update(goal):
            # Keep measuring while it is still in view: closer is better.
            new = self.seen(kind, 1.2, 2)
            if new is not None and np.hypot(*(new[:2] - best[0][:2])) < 0.15:
                best[0] = new
            return stop_at(best[0], stop[2], side)

        self.go_to(stop, update)
        return best[0]

    # ------------------------------------------------------------ the arm
    def send(self, pub, names, path):
        """path: [(joints, seconds from the previous point), ...]

        Checks that it happened, and sends it again if not: a topic message
        says nothing about whether it was obeyed.
        """
        for attempt in range(3):
            self.send_once(pub, names, path)
            now = [self.joints.get(n, 0.0) for n in names]
            if pub is self.arm:
                ok = max(abs(a - b) for a, b in zip(now, path[-1][0])) < 0.12
            else:
                # Shut is allowed to stop early: that is what holding looks like.
                ok = max(now) < 0.025 if path[-1][0][0] < 0.01 else min(now) > 0.028
            if ok:
                return
            self.get_logger().warn(
                "%s did not get there, sending it again (at %s, wanted %s)"
                % ("arm" if pub is self.arm else "gripper",
                   [round(v, 3) for v in now], [round(v, 3) for v in path[-1][0]]))
        raise Failed("the %s is not following its commands"
                     % ("arm" if pub is self.arm else "gripper"))

    def send_once(self, pub, names, path):
        m = JointTrajectory()
        m.joint_names = names
        t = 0.0
        for q, dt in path:
            t += dt
            p = JointTrajectoryPoint()
            p.positions = [float(v) for v in q]
            p.time_from_start.sec = int(t)
            p.time_from_start.nanosec = int((t % 1.0) * 1e9)
            m.points.append(p)
        pub.publish(m)
        self.wait(t + 0.4)

    def jaws(self, width, seconds=1.0):
        self.send(self.jaw, JAWS, [([width, width], seconds)])

    def held(self):
        return min(self.joints.get(j, 0.0) for j in JAWS) > JAW_HELD

    def solve(self, point, hand):
        """Six joint angles that put the tool point at `point` (odom)."""
        r, p = self.look_up("odom", "arm_mount")
        v = r.T @ (np.asarray(point) - p)
        got = ik(math.hypot(v[0], v[1]), v[2] - SHOULDER_Z, hand)
        if got is None:
            raise Failed("out of the arm's reach: %.2f m out, %+.2f m from the "
                         "shoulder" % (math.hypot(v[0], v[1]), v[2] - SHOULDER_Z))
        return [math.atan2(v[1], v[0]), *got[0], 0.0, 0.0], got[1]

    def reach(self, start, target, hand, seconds, settle=2):
        """Move the tool point from start to target in a straight line.

        The arm's springs sag about a centimetre under its own weight. So look
        where the tool point really ended up and correct for it.
        """
        start, target = np.asarray(start, float), np.asarray(target, float)
        n = 8
        path = [(self.solve(start + (target - start) * k / n, hand)[0], seconds / n)
                for k in range(1, n + 1)]
        self.send(self.arm, ARM, path)
        aim = target.copy()
        for _ in range(settle):
            aim += target - self.look_up("odom", "arm_tcp")[1]
            self.send(self.arm, ARM, [(self.solve(aim, hand)[0], 0.6)])
        err = target - self.look_up("odom", "arm_tcp")[1]
        return aim, float(np.linalg.norm(err))

    def stow(self):
        """Fold up first, and only then swing back over the trunk."""
        j1 = self.joints.get("arm_joint1", 0.0)
        rest = HOME if self.holding is None else CARRY
        self.send(self.arm, ARM, [([j1] + rest[1:], 3.0), (rest, 2.5)])

    def unfold(self, above, hand):
        q, _ = self.solve(above, hand)
        rest = HOME if self.holding is None else CARRY
        self.send(self.arm, ARM, [([q[0]] + rest[1:], 2.5), (q, 3.0)])

    def standing(self, spot, tall):
        """Does the side camera see the object, `tall` metres, upright at `spot`?

        Returns None if it does, else what is wrong. Letting go is no proof:
        something held crooked falls over the moment the jaws open.
        """
        side = "left" if self.look_up("arm_mount", "odom")[0][1] @ spot \
            + self.look_up("arm_mount", "odom")[1][1] > 0 else "right"
        self.side_img.pop(side, None)
        for _ in range(40):
            if side in self.side_img and side in self.side_k:
                break
            self.wait(0.1)
        else:
            return "no picture from the %s camera" % side
        m, k = self.side_img[side], self.side_k[side]
        img = np.frombuffer(m.data, np.uint8).reshape(m.height, m.step)
        img = np.ascontiguousarray(img[:, :m.width * 3].reshape(m.height, m.width, 3))
        if m.encoding == "bgr8":
            img = np.ascontiguousarray(img[:, :, ::-1])
        hsv = cv2.cvtColor(img, cv2.COLOR_RGB2HSV)
        red = (cv2.inRange(hsv, (0, 150, 60), (8, 255, 255))
               | cv2.inRange(hsv, (172, 150, 60), (180, 255, 255)))
        r, p = self.look_up(side + "_camera_optical_frame", "odom")
        v = r @ spot + p
        u0, v0 = k[0] * v[0] / v[2] + k[2], k[4] * v[1] / v[2] + k[5]
        px = k[0] / v[2]                          # pixels per metre out there
        n, _, stats, mid = cv2.connectedComponentsWithStats(red)
        for i in range(1, n):
            h, area = stats[i][3:5]
            if area > 40 and math.hypot(mid[i][0] - u0, mid[i][1] - v0) < 0.05 * px:
                return None if h > 0.75 * tall * px else "it is lying on its side"
        return "the %s camera does not see it there" % side

    # ------------------------------------------------------------ the job
    def grab(self):
        got = self.walk_beside("object")
        if got is None:
            return False
        for attempt in (1, 2):
            grip = got[:3] + [0, 0, ABOVE_MIDDLE]
            _, hand = self.solve(grip + [0, 0, LIFT], math.pi / 2)
            _, hand = self.solve(grip, hand)
            self.solve(grip + [0, 0, LIFT], hand)    # both ends, same hand angle
            self.say("reaching for it (attempt %d)" % attempt)
            self.jaws(JAW_OPEN)
            above = grip + [0, 0, LIFT]
            self.unfold(above, hand)
            self.reach(above, above, hand, 0.5, 1)
            aim, err = self.reach(above, grip, hand, 2.5)
            self.say("hand is %.0f mm from the aim point, closing" % (err * 1000))
            self.jaws(0.0, 1.2)
            self.wait(0.5)
            width = [self.joints.get(j, 0.0) for j in JAWS]
            self.reach(aim, aim + [0, 0, LIFT], hand, 2.0, 0)
            if self.held():
                self.holding = {"hand": hand, "height": float(got[4])}
                self.stow()
                if self.held():
                    self.say("GRABBED it: %.0f mm between the jaws"
                             % (22 + sum(width) * 1000))
                    return True
                self.holding = None
            self.say("nothing between the jaws")
            self.jaws(JAW_OPEN)
            self.stow()
        raise Failed("could not grab it in two attempts")

    def put_down(self):
        got = self.walk_beside("place")
        if got is None:
            return False
        if not self.held():
            self.holding = None
            raise Failed("dropped the object on the way")
        # got[2] is the middle of what was seen, got[4] how tall that was
        top = got[2] + got[4] / 2
        spot = np.array([got[0], got[1], top + self.holding["height"] / 2
                         + ABOVE_MIDDLE + 0.006])
        above = spot + [0, 0, LIFT]
        hand, tall = self.holding["hand"], self.holding["height"]
        self.solve(spot, hand)
        self.say("putting it down on the table, top at %.2f m" % top)
        self.unfold(above, hand)
        self.reach(above, above, hand, 0.5, 1)
        aim, _ = self.reach(above, spot, hand, 3.0)
        # A long walk leaves the object a few degrees askew in the jaws, and
        # let go like that it can topple. So loosen the grip to about a fifth,
        # press down gently until it stands flat, and only then let go.
        grip = min(self.joints.get(j, 0.0) for j in JAWS)
        self.send_once(self.jaw, JAWS, [([grip - 0.0015] * 2, 0.5)])
        self.send_once(self.arm, ARM, [(self.solve(aim - [0, 0, PRESS], hand)[0], 1.0)])
        self.wait(0.5)
        self.jaws(JAW_OPEN, 1.5)
        self.holding = None
        self.reach(aim, aim + [0, 0, LIFT], hand, 2.0, 0)
        self.jaws(0.0)
        self.stow()
        self.wait(0.5)
        wrong = self.standing(spot - [0, 0, ABOVE_MIDDLE], tall)
        if wrong:
            raise Failed("put it down, but %s" % wrong)
        self.say("PLACED it: the side camera sees it standing on the table")
        return True

    def send_goal(self, g, what):
        self.nav.wait_for_server()
        m = NavigateToPose.Goal()
        m.pose.header.frame_id = "map"
        m.pose.pose.position.x, m.pose.pose.position.y = float(g[0]), float(g[1])
        m.pose.pose.orientation.z = math.sin(g[2] / 2)
        m.pose.pose.orientation.w = math.cos(g[2] / 2)
        for _ in range(30):
            f = self.nav.send_goal_async(m)
            end = time.time() + 5
            while rclpy.ok() and not f.done() and time.time() < end:
                time.sleep(0.05)
            if f.done() and f.result() is not None and f.result().accepted:
                self.say("going to the %s goal (%.2f, %.2f)" % (what, g[0], g[1]))
                return
            time.sleep(2.0)              # Nav2 is still starting
        raise Failed("Nav2 did not accept the %s goal" % what)

    def run(self):
        while rclpy.ok() and self.now() <= 0:
            time.sleep(0.1)
        if self.auto:
            self.send_goal(self.get_parameter("pick_goal").value, "pick")
        else:
            self.nav.wait_for_server()
            self.say("ready: send a goal facing the red object, for example "
                     "with RViz's 2D Goal Pose button")
        while rclpy.ok():
            if self.arrived is None:
                time.sleep(0.1)
                continue
            self.arrived = None
            self.wait(1.5)                        # let the legs stop
            try:
                if self.holding is None:
                    if not self.grab():
                        self.say("goal reached, no red object in view")
                    elif self.auto:
                        self.send_goal(self.get_parameter("place_goal").value, "place")
                    else:
                        self.say("holding it: send the next goal, facing the "
                                 "green table")
                elif not self.put_down():
                    self.say("goal reached, no green table in view, still holding it")
                elif self.auto:
                    self.say("mission complete")
            except Failed as e:
                self.drive()
                self.say("FAILED: %s" % e)
                if self.holding is None:
                    self.jaws(0.0)
                self.stow()


def main():
    rclpy.init(args=sys.argv)
    node = PickPlace()
    ex = MultiThreadedExecutor(2)
    ex.add_node(node)
    threading.Thread(target=ex.spin, daemon=True).start()
    try:
        node.run()
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
