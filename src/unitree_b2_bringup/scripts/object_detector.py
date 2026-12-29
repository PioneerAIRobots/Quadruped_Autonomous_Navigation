#!/usr/bin/env python3
"""
object_detector.py - finds the thing to pick up, and the table to put it on,
with the front RGB-D camera.

Colour picks the pixels, depth turns them into metres: RED is the object, GREEN
is the place table. The largest blob of each colour is back-projected through
the camera model and moved into the odom frame.

  /detections         visualization_msgs/MarkerArray, one cylinder per thing
                      seen, namespace "object" or "place", in odom. pose is the
                      middle of it, scale its width and height in metres.
  /detections/image   the camera picture with the finds drawn on

A blob touching the edge of the picture is ignored: its middle is not where the
visible part's middle is.
"""

import sys

import cv2
import numpy as np
import rclpy
from message_filters import ApproximateTimeSynchronizer, Subscriber
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image
from tf2_ros import Buffer, TransformException, TransformListener
from visualization_msgs.msg import Marker, MarkerArray

# HSV ranges, OpenCV's 0-180 hue. Red wraps round zero, so it needs two.
COLOURS = {
    "object": [((0, 150, 60), (8, 255, 255)), ((172, 150, 60), (180, 255, 255))],
    "place": [((45, 120, 40), (80, 255, 255))],
}
PAINT = {"object": (1.0, 0.1, 0.1), "place": (0.1, 0.9, 0.2)}


def rotation(q):
    x, y, z, w = q.x, q.y, q.z, q.w
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


class ObjectDetector(Node):

    def __init__(self):
        super().__init__("object_detector")
        self.declare_parameter("camera", "/camera/front")
        self.declare_parameter("frame", "odom")
        self.declare_parameter("min_pixels", 60)
        self.declare_parameter("max_range", 4.0)
        cam = self.get_parameter("camera").value
        self.frame = self.get_parameter("frame").value
        self.min_px = self.get_parameter("min_pixels").value
        self.max_range = self.get_parameter("max_range").value

        self.k = None
        self.tf = Buffer()
        self.tfl = TransformListener(self.tf, self, spin_thread=True)
        self.create_subscription(CameraInfo, cam + "/camera_info", self.on_info,
                                 qos_profile_sensor_data)
        self.subs = [Subscriber(self, Image, cam + t, qos_profile=qos_profile_sensor_data)
                     for t in ("/image_raw", "/depth/image_raw")]
        self.sync = ApproximateTimeSynchronizer(self.subs, 5, 0.03)
        self.sync.registerCallback(self.on_images)
        self.pub = self.create_publisher(MarkerArray, "/detections", 5)
        self.pub_img = self.create_publisher(Image, "/detections/image", 2)
        self.seen = set()

    def on_info(self, m):
        self.k = (m.k[0], m.k[4], m.k[2], m.k[5])

    def on_images(self, rgb, dep):
        if self.k is None:
            return
        img = np.frombuffer(rgb.data, np.uint8).reshape(rgb.height, rgb.step)
        img = img[:, :rgb.width * 3].reshape(rgb.height, rgb.width, 3)
        if rgb.encoding == "bgr8":
            img = img[:, :, ::-1]
        img = np.ascontiguousarray(img)
        depth = np.frombuffer(dep.data, np.float32).reshape(dep.height, dep.width)
        try:
            t = self.tf.lookup_transform(self.frame, rgb.header.frame_id,
                                         Time.from_msg(rgb.header.stamp),
                                         Duration(seconds=0.3)).transform
        except TransformException:
            return                      # normal for the first few seconds
        rot = rotation(t.rotation)
        cam = np.array([t.translation.x, t.translation.y, t.translation.z])

        hsv = cv2.cvtColor(img, cv2.COLOR_RGB2HSV)
        view = img.copy()
        out = MarkerArray()
        for name, ranges in COLOURS.items():
            hit = self.find(hsv, depth, ranges, rot, cam)
            if hit is None:
                continue
            (u, v, w, h), centre, width, height = hit
            cv2.rectangle(view, (u, v), (u + w, v + h), (255, 255, 0), 2)
            cv2.putText(view, "%s %.2f m" % (name, np.linalg.norm(centre - cam)),
                        (u, max(14, v - 6)), cv2.FONT_HERSHEY_SIMPLEX, 0.55,
                        (255, 255, 0), 2)
            m = Marker()
            m.header.frame_id = self.frame
            m.header.stamp = rgb.header.stamp
            m.ns, m.id, m.type, m.action = name, 0, Marker.CYLINDER, Marker.ADD
            m.pose.position.x, m.pose.position.y, m.pose.position.z = map(float, centre)
            m.pose.orientation.w = 1.0
            m.scale.x = m.scale.y = float(width)
            m.scale.z = float(height)
            m.color.r, m.color.g, m.color.b = PAINT[name]
            m.color.a = 0.7
            m.lifetime = Duration(seconds=1.0).to_msg()
            out.markers.append(m)
            if name not in self.seen:
                self.seen.add(name)
                self.get_logger().info(
                    "first saw %s at (%.2f, %.2f, %.2f) in %s"
                    % (name, *centre, self.frame))
        if out.markers:
            self.pub.publish(out)
        if self.pub_img.get_subscription_count():
            o = Image()
            o.header, o.height, o.width = rgb.header, rgb.height, rgb.width
            o.encoding, o.step, o.data = "rgb8", rgb.width * 3, view.tobytes()
            self.pub_img.publish(o)

    def find(self, hsv, depth, ranges, rot, cam):
        mask = np.zeros(hsv.shape[:2], np.uint8)
        for lo, hi in ranges:
            mask |= cv2.inRange(hsv, np.array(lo), np.array(hi))
        n, lab, stats, _ = cv2.connectedComponentsWithStats(mask, connectivity=8)
        if n < 2:
            return None
        i = 1 + int(np.argmax(stats[1:, cv2.CC_STAT_AREA]))
        u, v, w, h, area = (int(a) for a in stats[i])
        if (area < self.min_px or u <= 1 or v <= 1
                or u + w >= hsv.shape[1] - 1 or v + h >= hsv.shape[0] - 1):
            return None
        vs, us = np.nonzero(lab == i)
        z = depth[vs, us]
        ok = np.isfinite(z) & (z > 0.15) & (z < self.max_range)
        if ok.sum() < self.min_px // 2:
            return None
        us, vs, z = us[ok], vs[ok], z[ok]
        near = np.abs(z - np.median(z)) < 0.25      # edge pixels see past it
        us, vs, z = us[near], vs[near], z[near]
        fx, fy, cx, cy = self.k
        pts = np.stack([(us - cx) * z / fx, (vs - cy) * z / fy, z], 1) @ rot.T + cam

        # The camera sees only the near face. The middle is half a width behind
        # it, and for something round the width is the width of the outline.
        rel = pts[:, :2] - cam[:2]
        aim = np.array([(u + w / 2 - cx) / fx, 0.0, 1.0]) @ rot.T
        aim = aim[:2] / np.linalg.norm(aim[:2])
        side = rel @ np.array([-aim[1], aim[0]])
        width = np.percentile(side, 99) - np.percentile(side, 1)
        mid = 0.5 * (np.percentile(side, 99) + np.percentile(side, 1))
        core = np.abs(side - mid) < 0.25 * width + 0.003
        if not core.any():
            return None
        dist = np.median((rel @ aim)[core]) + 0.47 * width
        xy = cam[:2] + aim * dist + np.array([-aim[1], aim[0]]) * mid
        lo, hi = np.percentile(pts[:, 2], (1, 99))
        return (u, v, w, h), np.array([*xy, 0.5 * (lo + hi)]), width, hi - lo


def main():
    rclpy.init(args=sys.argv)
    node = ObjectDetector()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
