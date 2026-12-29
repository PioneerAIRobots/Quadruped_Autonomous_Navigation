#!/usr/bin/env python3
"""
odom_tf.py - publishes the odom -> base_footprint transform Nav2 needs.

Nav2 wants a continuous odom -> base_footprint transform; SLAM supplies
map -> odom on top of it. Gazebo's p3d plugin publishes ground-truth
odometry on /ground_truth/odom but broadcasts no transform at all, so
without this node the TF tree has a hole in it and the whole stack sits
there waiting.

This is GROUND TRUTH, not estimated odometry. It does not drift, which is
convenient and also unlike the real robot: on hardware this would come from
leg kinematics and the IMU, and it would drift, and SLAM would be correcting
something real. Worth remembering before concluding that localisation here
is better than it would be on the actual B2.
"""

import sys

import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from tf2_ros import TransformBroadcaster
from geometry_msgs.msg import TransformStamped


class OdomTf(Node):

    def __init__(self):
        super().__init__("odom_tf")
        self.declare_parameter("odom_topic", "/ground_truth/odom")
        self.declare_parameter("parent_frame", "odom")
        self.declare_parameter("child_frame", "base_footprint")

        self.parent = self.get_parameter("parent_frame").value
        self.child = self.get_parameter("child_frame").value
        self.bc = TransformBroadcaster(self)
        self.create_subscription(
            Odometry, self.get_parameter("odom_topic").value, self.on_odom, 20)
        self.get_logger().info(
            f"broadcasting {self.parent} -> {self.child} from ground truth")

    def on_odom(self, m):
        t = TransformStamped()
        t.header.stamp = m.header.stamp
        t.header.frame_id = self.parent
        t.child_frame_id = self.child
        t.transform.translation.x = m.pose.pose.position.x
        t.transform.translation.y = m.pose.pose.position.y
        t.transform.translation.z = m.pose.pose.position.z
        t.transform.rotation = m.pose.pose.orientation
        self.bc.sendTransform(t)


def main():
    rclpy.init(args=sys.argv)
    try:
        rclpy.spin(OdomTf())
    except KeyboardInterrupt:
        pass
    finally:
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
