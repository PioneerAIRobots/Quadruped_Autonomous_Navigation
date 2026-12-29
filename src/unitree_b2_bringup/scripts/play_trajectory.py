#!/usr/bin/env python3
"""
Replay the exact gait that SolidWorks animated.

G_Export / F_Animate.ExportGaitCSV writes
    solidworks/export/gait_trot.csv
with one row per animation frame and 12 joint angles per row, in the same
order as the joint_trajectory_controller expects.

    ros2 run unitree_b2_bringup play_trajectory.py /path/to/gait_trot.csv
    ros2 run unitree_b2_bringup play_trajectory.py /path/to/gait_trot.csv --loop 5
"""
import argparse
import csv
import sys

import rclpy
from builtin_interfaces.msg import Duration
from rclpy.action import ActionClient
from rclpy.node import Node
from control_msgs.action import FollowJointTrajectory
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

JOINTS = [
    "FL_hip_joint", "FL_thigh_joint", "FL_calf_joint",
    "FR_hip_joint", "FR_thigh_joint", "FR_calf_joint",
    "RL_hip_joint", "RL_thigh_joint", "RL_calf_joint",
    "RR_hip_joint", "RR_thigh_joint", "RR_calf_joint",
]


class GaitPlayer(Node):
    def __init__(self, csv_path, loops):
        super().__init__("gait_player")
        self.client = ActionClient(
            self, FollowJointTrajectory,
            "/joint_trajectory_controller/follow_joint_trajectory")
        self.traj = self._load(csv_path, loops)

    def _load(self, path, loops):
        rows = []
        with open(path, newline="") as fh:
            for row in csv.DictReader(fh):
                rows.append((float(row["time"]), [float(row[j]) for j in self._cols()]))
        if not rows:
            raise SystemExit(f"no rows in {path}")

        traj = JointTrajectory()
        traj.joint_names = JOINTS
        cycle = rows[-1][0] - rows[0][0] + (rows[1][0] - rows[0][0])
        t_off = 0.0
        for _ in range(loops):
            for t, q in rows:
                p = JointTrajectoryPoint()
                p.positions = q
                tt = t + t_off
                p.time_from_start = Duration(sec=int(tt), nanosec=int((tt % 1.0) * 1e9))
                traj.points.append(p)
            t_off += cycle
        return traj

    @staticmethod
    def _cols():
        # CSV column order written by ExportGaitCSV
        out = []
        for leg in ("FL", "FR", "RL", "RR"):
            out += [f"{leg}_hip_roll", f"{leg}_hip_pitch", f"{leg}_knee"]
        return out

    def run(self):
        self.get_logger().info("waiting for joint_trajectory_controller action server...")
        if not self.client.wait_for_server(timeout_sec=10.0):
            self.get_logger().error("action server not available")
            return 1
        goal = FollowJointTrajectory.Goal()
        goal.trajectory = self.traj
        self.get_logger().info(f"sending {len(self.traj.points)} trajectory points")
        future = self.client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, future)
        handle = future.result()
        if not handle.accepted:
            self.get_logger().error("goal rejected")
            return 1
        result_future = handle.get_result_async()
        rclpy.spin_until_future_complete(self, result_future)
        self.get_logger().info("gait finished")
        return 0


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("csv")
    ap.add_argument("--loop", type=int, default=1)
    args = ap.parse_args()

    rclpy.init()
    node = GaitPlayer(args.csv, args.loop)
    rc = node.run()
    node.destroy_node()
    rclpy.shutdown()
    sys.exit(rc)


if __name__ == "__main__":
    main()
