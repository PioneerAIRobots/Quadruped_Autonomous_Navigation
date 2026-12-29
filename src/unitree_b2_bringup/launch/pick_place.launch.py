#!/usr/bin/env python3
"""
pick_place.launch.py - navigation, plus: see an object, grab it, place it.

    ros2 launch unitree_b2_bringup pick_place.launch.py              # you give the goals
    ros2 launch unitree_b2_bringup pick_place.launch.py auto:=true   # it runs by itself

Starts everything navigation.launch.py does, in the same world with two tables
and a red box added, and then

  object_detector.py   finds the box and the green table with the front camera
  pick_place.py        acts whenever a navigation goal is reached

Every argument of navigation.launch.py and gazebo.launch.py works here too.
"""

import os
import sys
import tempfile

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription,
                            TimerAction)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


def _arg(name, default):
    """See navigation.launch.py: values needed while this file is evaluated."""
    for a in sys.argv:
        if a.startswith(name + ":="):
            return a.split(":=", 1)[1]
    return default


def generate_launch_description():
    share = get_package_share_directory("unitree_b2_bringup")
    worlds = os.path.join(share, "worlds")

    # Paste the tables and the box into the world. Spawning them afterwards
    # would race with the robot's own spawn.
    with open(os.path.join(worlds, _arg("world", "office") + ".world")) as f:
        world = f.read()
    with open(os.path.join(worlds, "pick_place_objects.sdf")) as f:
        things = f.read()
    head, sep, tail = world.rpartition("</world>")
    if not sep:
        raise RuntimeError("the world file has no </world>")
    tmp = tempfile.NamedTemporaryFile("w", prefix="b2_pick_", suffix=".world",
                                      delete=False)
    tmp.write(head + things + sep + tail)
    tmp.close()
    # The included launch files read sys.argv - see navigation.launch.py.
    sys.argv = [a for a in sys.argv if not a.startswith("world:=")]
    sys.argv.append("world:=" + tmp.name[:-len(".world")])

    auto = _arg("auto", "false").lower() in ("true", "1", "yes")
    nav = IncludeLaunchDescription(PythonLaunchDescriptionSource(
        os.path.join(share, "launch", "navigation.launch.py")))
    detector = Node(
        package="unitree_b2_bringup", executable="object_detector.py",
        name="object_detector", output="screen",
        parameters=[{"use_sim_time": True}])
    mission = Node(
        package="unitree_b2_bringup", executable="pick_place.py",
        name="pick_place", output="screen",
        parameters=[{"use_sim_time": True, "auto": auto}])

    return LaunchDescription([
        DeclareLaunchArgument("auto", default_value="false"),
        nav,
        TimerAction(period=20.0, actions=[detector]),
        TimerAction(period=50.0, actions=[mission]),
    ])
