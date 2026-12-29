#!/usr/bin/env python3
"""
navigation.launch.py - the robot, the world, SLAM and Nav2 in one command.

    ros2 launch unitree_b2_bringup navigation.launch.py

Then give it a goal, either from RViz's "2D Goal Pose" button or from a
terminal:

    ros2 topic pub --once /goal_pose geometry_msgs/msg/PoseStamped \\
      '{header: {frame_id: map}, pose: {position: {x: 3.0, y: 0.0},
        orientation: {w: 1.0}}}'

What runs, and why in this order:

  gazebo.launch.py        the robot, the world, and the gait controller that
                          turns /cmd_vel into footsteps
  pointcloud_to_laserscan flattens the 32-ring LiDAR into the /scan that both
                          SLAM and the costmaps need
  low_obstacles.py        marks things too low for /scan, such as the 10 cm
                          step, in the costmaps
  slam_toolbox            builds the map and publishes map -> odom
  nav2                    plans and drives

Nav2 is started LAST and on a timer. It is not a cosmetic delay: every Nav2
server needs TF from map to base_footprint before it will configure, and that
chain is only complete once Gazebo has spawned the robot, the controllers have
activated, odom_tf is publishing odom -> base_footprint, and slam_toolbox has
seen a scan and published map -> odom. Start Nav2 before all that and the
lifecycle manager times out waiting for transforms, marks the servers failed,
and nothing recovers on its own.

Arguments:
  world        world file in worlds/, without .world  (default office)
  slam         true to map as it goes, false to use a saved map (default true)
  map          map yaml to load when slam:=false
  low_obstacles  false to hide low things from Nav2 again (default true)
  params       another Nav2 parameter file, for trying settings out
  rviz         true to open RViz with the navigation view (default true)
  autostart    true to bring the Nav2 lifecycle up automatically (default true)
  legs_controller  effort (default; the trot needs it) or group_position
  gait.gait    trot (default), walk or crawl
"""

import os
import sys

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription,
                            TimerAction)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


def _arg(name, default):
    """Read name:=value off the command line.

    The same helper gazebo.launch.py uses, and for the same reason: these
    values are needed while the description is being built, not later when a
    LaunchConfiguration would be resolved.
    """
    for a in sys.argv:
        if a.startswith(name + ":="):
            return a.split(":=", 1)[1]
    return default


def generate_launch_description():
    bringup = get_package_share_directory("unitree_b2_bringup")
    desc = get_package_share_directory("unitree_b2_description")

    world = _arg("world", "office")
    use_slam = _arg("slam", "true").lower() == "true"
    use_low = _arg("low_obstacles", "true").lower() == "true"
    use_rviz = _arg("rviz", "true").lower() == "true"
    autostart = _arg("autostart", "true").lower() == "true"
    map_yaml = _arg("map", os.path.join(bringup, "maps", "office.yaml"))

    nav2_params = _arg("params", os.path.join(bringup, "config",
                                              "nav2_params.yaml"))
    slam_params = os.path.join(bringup, "config", "slam_toolbox.yaml")
    p2l_params = os.path.join(bringup, "config", "pointcloud_to_laserscan.yaml")
    rviz_file = os.path.join(desc, "rviz", "navigation.rviz")

    # Settings for the included gazebo.launch.py have to go through sys.argv,
    # NOT launch_arguments, and the difference is not cosmetic.
    #
    # gazebo.launch.py reads its options with the same _arg() helper used
    # above, because it needs them while it is building the robot description
    # rather than later when a LaunchConfiguration would resolve. _arg() reads
    # sys.argv, and launch_arguments passed to an include never appear there -
    # they would be accepted in silence and ignored. For `gazebo_rviz` that
    # would mean a second RViz; for `legs_controller` it would mean the trajectory
    # controller instead of the gait, so /cmd_vel would go nowhere and the
    # robot would stand perfectly still while Nav2 drove into a timeout.
    #
    # Anything the user typed themselves is left alone.
    #
    # It is `gazebo_rviz` and not `rviz` because launch evaluates this file
    # twice when pick_place.launch.py includes it. An `rviz:=false` added here
    # the first time was read as the user's own the second time, so the mission
    # never opened RViz.
    for name, value in (("legs_controller", "effort"),
                        ("gazebo_rviz", "false"),
                        ("world", world)):
        if not any(a.startswith(name + ":=") for a in sys.argv):
            sys.argv.append(f"{name}:={value}")

    sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(bringup, "launch", "gazebo.launch.py")))

    scan = Node(
        package="pointcloud_to_laserscan",
        executable="pointcloud_to_laserscan_node",
        name="pointcloud_to_laserscan",
        parameters=[p2l_params, {"use_sim_time": True}],
        remappings=[("cloud_in", "/lidar/points"), ("scan", "/scan")],
        output="screen",
    )

    low = Node(
        package="unitree_b2_bringup",
        executable="low_obstacles.py",
        name="low_obstacles",
        parameters=[{"use_sim_time": True}],
        output="screen",
    )

    slam = Node(
        package="slam_toolbox",
        executable="async_slam_toolbox_node",
        name="slam_toolbox",
        parameters=[slam_params, {"use_sim_time": True}],
        output="screen",
    ) if use_slam else None

    nav2 = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory("nav2_bringup"),
                         "launch", "navigation_launch.py")),
        launch_arguments={
            "use_sim_time": "true",
            "params_file": nav2_params,
            "autostart": str(autostart).lower(),
        }.items(),
    )

    # Localisation against a saved map, for slam:=false.
    localisation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory("nav2_bringup"),
                         "launch", "localization_launch.py")),
        launch_arguments={
            "use_sim_time": "true",
            "params_file": nav2_params,
            "map": map_yaml,
            "autostart": str(autostart).lower(),
        }.items(),
    )

    rviz = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        arguments=["-d", rviz_file],
        parameters=[{"use_sim_time": True}],
        output="log",
    )

    actions = [
        DeclareLaunchArgument("world", default_value="office"),
        DeclareLaunchArgument("slam", default_value="true"),
        DeclareLaunchArgument("low_obstacles", default_value="true"),
        DeclareLaunchArgument("rviz", default_value="true"),
        DeclareLaunchArgument("autostart", default_value="true"),
        sim,
        # The scan bridge can start early; it simply waits for the cloud.
        TimerAction(period=10.0, actions=[scan] + ([low] if use_low else [])),
    ]

    # 25 s: the robot spawns at 8 s, takes ~8 s to load with all its sensors,
    # the five controller spawners then run one at a time at about 1.6 s each,
    # and the gait spends 2.5 s easing into its stance. Only after all of that
    # does odom -> base_footprint exist.
    if use_slam:
        actions.append(TimerAction(period=25.0, actions=[slam]))
    else:
        actions.append(TimerAction(period=25.0, actions=[localisation]))

    # 45 s, and the extra ten seconds over the obvious 35 are not padding.
    # slam_toolbox must have seen a scan and be publishing map -> odom before
    # Nav2 configures, but more importantly Nav2's lifecycle transitions must
    # not land while Gazebo is still loading the robot: under that load the
    # change_state responses time out in transit, the lifecycle manager waits
    # for replies that were already dropped, and the stack stays stuck
    # half-configured with nothing reported as failed.
    actions.append(TimerAction(period=45.0, actions=[nav2]))

    # RViz LAST, after Nav2 is up. It used to start at 12 s, in the middle of
    # everything else, and it is not a cheap process - it builds a scene,
    # subscribes to a 50000-point cloud and two costmaps, and competes for the
    # same GPU Gazebo is rendering with. Starting it here costs nothing but
    # a few seconds of blank window.
    if use_rviz:
        actions.append(TimerAction(period=60.0, actions=[rviz]))

    return LaunchDescription(actions)
