#!/usr/bin/env python3
"""
low_obstacles.py - shows Nav2 the things /scan is too high to see.

/scan is cut from the 3D LiDAR between 0.45 and 1.20 m, because lower than
that the robot's own legs fill the picture. Anything shorter than 0.45 m is
therefore missing from it, including the 10 cm step in office.world, which the
feet (8 cm lift) cannot climb.

This node reads the whole cloud instead. Each point is moved into the level
odom frame, so its z is a true height above the floor however much the body is
rocking, and is then one of:

    |z| < floor_band                floor seen: evidence the cell is clear
    min_height < z < max_height     something is standing there
    inside the robot's own outline  ignored: legs and belly

Evidence is counted per 5 cm cell and remembered, because the lowest LiDAR ring
meets the floor over a metre ahead of the scanner: the robot cannot see a step
it is right beside.

Two clouds go out for the costmaps' low_obstacle_layer:

    /low_obstacles         every cell currently believed blocked, grown by
                           `margin`. Cells beside something tall are left to
                           /scan. Nav2 checks
                           only the robot's centre, which protects its half
                           width (0.26 m) but not its nose (0.44 m). A body can
                           lean close to a wall; a foot cannot land on a step
                           edge. Walls are not grown, or doorways would close. The
                           margin is small because it is a hard keep-out; the
                           wide berth comes from the global inflation_layer.
    /low_obstacles/clear   a ring round the robot. Raytracing out to it wipes
                           the layer just before the marks are redrawn, so an
                           obstacle that has gone does not linger.

It assumes a flat floor at odom z = 0 and a good attitude. In simulation both
are exact. On the real robot attitude comes from the IMU, and 1 degree of error
is 7 cm of height at 4 m, so max_range would have to come down.
"""

import sys

import numpy as np
import rclpy
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import PointCloud2, PointField
from tf2_ros import Buffer, TransformException, TransformListener


def cloud_xyz(msg):
    """The finite x, y, z of a PointCloud2, as an N x 3 array."""
    off = {f.name: f.offset for f in msg.fields}
    dt = np.dtype({"names": ["x", "y", "z"], "formats": ["<f4"] * 3,
                   "offsets": [off["x"], off["y"], off["z"]],
                   "itemsize": msg.point_step})
    a = np.frombuffer(msg.data, dtype=dt, count=msg.width * msg.height)
    p = np.stack([a["x"], a["y"], a["z"]], axis=1).astype(np.float64)
    return p[np.isfinite(p).all(axis=1)]


def make_cloud(points, frame, stamp):
    p = np.asarray(points, dtype="<f4").reshape(-1, 3)
    m = PointCloud2()
    m.header.frame_id = frame
    m.header.stamp = stamp
    m.height, m.width = 1, len(p)
    m.fields = [PointField(name=n, offset=4 * i, datatype=PointField.FLOAT32,
                           count=1) for i, n in enumerate("xyz")]
    m.point_step = 12
    m.row_step = 12 * len(p)
    m.is_dense = True
    m.data = p.tobytes()
    return m


def matrix(tf):
    """Rotation and translation of a TransformStamped."""
    q, t = tf.transform.rotation, tf.transform.translation
    x, y, z, w = q.x, q.y, q.z, q.w
    r = np.array([
        [1 - 2*(y*y + z*z), 2*(x*y - z*w), 2*(x*z + y*w)],
        [2*(x*y + z*w), 1 - 2*(x*x + z*z), 2*(y*z - x*w)],
        [2*(x*z - y*w), 2*(y*z + x*w), 1 - 2*(x*x + y*y)]])
    return r, np.array([t.x, t.y, t.z])


class LowObstacles(Node):

    def __init__(self):
        super().__init__("low_obstacles")
        p = lambda n, v: self.declare_parameter(n, v).value
        self.fixed = p("fixed_frame", "odom")
        self.base = p("base_frame", "base_footprint")
        self.floor = p("floor_band", 0.03)
        self.lo = p("min_height", 0.05)     # below the 8 cm foot lift
        self.hi = p("max_height", 0.50)     # overlaps /scan's 0.45
        self.rmax = p("max_range", 6.0)
        self.self_x = p("self_half_length", 0.70)
        self.self_y = p("self_half_width", 0.36)
        self.need = p("hits_to_mark", 3)    # clouds, at 5 Hz
        self.cap = p("max_evidence", 10)
        self.res = p("resolution", 0.05)
        margin = p("margin", 0.05)
        self.half = p("half_extent", 20.0)
        self.ring = p("clear_radius", 9.0)

        self.n = int(round(2 * self.half / self.res))
        self.score = np.zeros(self.n * self.n, dtype=np.int16)
        self.tall = np.zeros(self.n * self.n, dtype=np.int16)
        self.grow = self.disc(margin)
        self.beside = self.disc(0.15)
        self.pending = None
        self.was = 0

        self.buf = Buffer(cache_time=Duration(seconds=10.0))
        self.tfl = TransformListener(self.buf, self)
        self.pub = self.create_publisher(PointCloud2, "/low_obstacles", 5)
        self.pub_clear = self.create_publisher(
            PointCloud2, "/low_obstacles/clear", 5)
        self.create_subscription(PointCloud2, "/lidar/points", self.on_cloud,
                                 qos_profile_sensor_data)
        # The transform for a cloud's stamp can arrive after the cloud, so it
        # is parked here and retried rather than waited for in the callback.
        self.create_timer(0.03, self.work)
        self.get_logger().info(
            f"marking anything {self.lo:.2f}-{self.hi:.2f} m high "
            f"within {self.rmax:.1f} m")

    def disc(self, radius):
        """Cell offsets (di, dj) within radius of a cell."""
        k = int(np.ceil(radius / self.res))
        d = np.mgrid[-k:k + 1, -k:k + 1].reshape(2, -1).T
        return d[np.hypot(d[:, 0], d[:, 1]) * self.res <= radius + 1e-9]

    def spread(self, cells, offsets):
        """Every cell within the offsets of the given cells."""
        i = (cells[:, None] % self.n + offsets[:, 0]).ravel()
        j = (cells[:, None] // self.n + offsets[:, 1]).ravel()
        ok = (i >= 0) & (i < self.n) & (j >= 0) & (j < self.n)
        return np.unique(j[ok] * self.n + i[ok])

    def on_cloud(self, m):
        if self.pending is None:
            self.pending = m
            return
        age = (Time.from_msg(m.header.stamp)
               - Time.from_msg(self.pending.header.stamp))
        if age > Duration(seconds=1.0):     # never got its transform
            self.pending = m

    def work(self):
        m = self.pending
        if m is None:
            return
        when = Time.from_msg(m.header.stamp)
        try:
            r_f, t_f = matrix(self.buf.lookup_transform(
                self.fixed, m.header.frame_id, when))
            r_b, t_b = matrix(self.buf.lookup_transform(
                self.base, m.header.frame_id, when))
        except TransformException:
            return
        self.pending = None

        pts = cloud_xyz(m)
        pts = pts[np.hypot(pts[:, 0], pts[:, 1]) < self.rmax]
        body = pts @ r_b.T + t_b
        pts = pts[(np.abs(body[:, 0]) > self.self_x)
                  | (np.abs(body[:, 1]) > self.self_y)] @ r_f.T + t_f

        ij = np.floor((pts[:, :2] + self.half) / self.res).astype(np.int64)
        ok = ((ij >= 0) & (ij < self.n)).all(axis=1)
        cell, z = ij[ok, 1] * self.n + ij[ok, 0], pts[ok, 2]

        hit = np.unique(cell[(z > self.lo) & (z < self.hi)])
        clear = np.setdiff1d(cell[np.abs(z) < self.floor], hit)
        self.score[hit] = np.minimum(self.score[hit] + 1, self.cap)
        self.score[clear] = np.maximum(self.score[clear] - 1, 0)

        high = np.unique(cell[(z >= self.hi) & (z < 1.2)])
        self.tall[high] = np.minimum(self.tall[high] + 1, self.cap)
        self.tall[clear] = np.maximum(self.tall[clear] - 1, 0)

        c = np.flatnonzero(self.score >= self.need)
        # Low on its own, not the foot of a wall, pillar or crate.
        low = np.setdiff1d(c, self.spread(np.flatnonzero(self.tall),
                                          self.beside))
        c = self.spread(low, self.grow)
        xy = (np.stack([c % self.n, c // self.n], axis=1) + 0.5) * self.res \
            - self.half
        marks = np.column_stack([xy, np.full(len(c), 0.2)])

        a = np.linspace(-np.pi, np.pi, 2048, endpoint=False)
        ring = np.column_stack([t_f[0] + self.ring * np.cos(a),
                                t_f[1] + self.ring * np.sin(a),
                                np.full(len(a), 0.2)])
        self.pub_clear.publish(make_cloud(ring, self.fixed, m.header.stamp))
        self.pub.publish(make_cloud(marks, self.fixed, m.header.stamp))

        if len(c) and not self.was:
            self.get_logger().info("first low obstacles marked")
        self.was = len(c)


def main():
    rclpy.init(args=sys.argv)
    try:
        rclpy.spin(LowObstacles())
    except KeyboardInterrupt:
        pass
    finally:
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
