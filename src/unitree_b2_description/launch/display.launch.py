#!/usr/bin/env python3
"""
Show the robot in RViz2, with sliders for all 20 joints.

    ros2 launch unitree_b2_description display.launch.py
    ros2 launch unitree_b2_description display.launch.py use_mesh:=false
    ros2 launch unitree_b2_description display.launch.py use_arm:=false
    ros2 launch unitree_b2_description display.launch.py gui:=false
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare

try:
    from ament_index_python.packages import get_package_share_directory
    get_package_share_directory("joint_state_publisher_gui")
    HAVE_JSP_GUI = True
except Exception:
    # joint_state_publisher_gui is a separate apt package and is often not
    # installed on a bare ros-humble-desktop. Asking for a node that is not
    # there kills the whole launch, taking RViz with it, so fall back to the
    # plain publisher: no sliders, but the robot still renders.
    HAVE_JSP_GUI = False


def generate_launch_description():
    pkg = FindPackageShare("unitree_b2_description")

    use_mesh = LaunchConfiguration("use_mesh")
    use_arm = LaunchConfiguration("use_arm")
    gui = LaunchConfiguration("gui")

    xacro_file = PathJoinSubstitution([pkg, "urdf", "unitree_b2.urdf.xacro"])
    rviz_file = PathJoinSubstitution([pkg, "rviz", "view_robot.rviz"])

    # ParameterValue(..., value_type=str) is not optional on Humble. Without
    # it launch tries to parse the generated URDF as YAML and dies with
    # "Unable to parse the value of parameter robot_description as yaml",
    # taking RViz down with it before anything appears on screen.
    robot_description = {
        "robot_description": ParameterValue(
            Command([
                "xacro ", xacro_file,
                " use_mesh:=", use_mesh,
                " use_arm:=", use_arm,
                " use_gazebo:=false",
                " use_ros2_control:=false",
            ]),
            value_type=str)
    }

    # With the GUI present, `gui:=true` gives sliders and `gui:=false` the
    # plain publisher. Without it, the plain publisher runs either way - it
    # holds every joint at zero, which is enough to see the robot and its
    # frames, just not to pose it.
    slider_node = Node(
        package="joint_state_publisher_gui", executable="joint_state_publisher_gui",
        condition=IfCondition(gui), output="screen")
    plain_node = Node(
        package="joint_state_publisher", executable="joint_state_publisher",
        condition=UnlessCondition(gui), output="screen")
    plain_always = Node(
        package="joint_state_publisher", executable="joint_state_publisher",
        output="screen")

    jsp = [slider_node, plain_node] if HAVE_JSP_GUI else [plain_always]

    return LaunchDescription([
        DeclareLaunchArgument("use_mesh", default_value="true",
                              description="Use the STL meshes exported from SolidWorks"),
        DeclareLaunchArgument("use_arm", default_value="true",
                              description="Include the Z1-style manipulator"),
        DeclareLaunchArgument("gui", default_value="true",
                              description="Show the joint_state_publisher_gui sliders"),

        Node(package="robot_state_publisher", executable="robot_state_publisher",
             output="screen", parameters=[robot_description]),

        *jsp,

        Node(package="rviz2", executable="rviz2", name="rviz2",
             arguments=["-d", rviz_file], output="screen"),
    ])
