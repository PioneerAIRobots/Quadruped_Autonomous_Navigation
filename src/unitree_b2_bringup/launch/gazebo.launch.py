#!/usr/bin/env python3
"""
Spawn the quadruped in Gazebo Classic with ros2_control running.

    ros2 launch unitree_b2_bringup gazebo.launch.py

Then:
    ros2 control list_controllers
    ros2 topic echo /lidar/points --once
    ros2 run unitree_b2_bringup play_trajectory.py <gait_trot.csv>
"""
import os
import re
import sys
import tempfile

import xacro
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess,
                            IncludeLaunchDescription, RegisterEventHandler,
                            TimerAction)
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.descriptions import ParameterValue


def _arg(name, default):
    """Read a `name:=value` launch argument straight off the command line.

    The URDF has to be built while this file is being evaluated, before
    launch resolves its LaunchConfigurations, so the usual substitution is
    not available yet. Reading argv is the honest way to still honour
    `use_mesh:=false` and `use_arm:=false` on the command line.
    """
    for a in sys.argv:
        if a.startswith(name + ":="):
            return a.split(":=", 1)[1]
    return default


def _gait_overrides():
    """Collect `gait.<name>:=<value>` arguments into a parameter dict.

    Everything gait_controller.py declares becomes tunable without editing or
    rebuilding: gait.balance:=false, gait.balance_kp_roll:=0.08,
    gait.body_height:=0.40, and so on. Values are typed by what they look
    like, because ROS parameters are strict about it - declare a float and
    pass an int and the node refuses to start.
    """
    out = {}
    for a in sys.argv:
        if not a.startswith("gait.") or ":=" not in a:
            continue
        key, raw = a[len("gait."):].split(":=", 1)
        low = raw.strip().lower()
        if low in ("true", "false"):
            out[key] = (low == "true")
        else:
            try:
                out[key] = float(raw)
            except ValueError:
                out[key] = raw
    return out


def generate_launch_description():
    desc_share = get_package_share_directory("unitree_b2_description")
    bringup_share = get_package_share_directory("unitree_b2_bringup")

    xacro_file = os.path.join(desc_share, "urdf", "unitree_b2.urdf.xacro")
    world_file = os.path.join(bringup_share, "worlds",
                              _arg("world", "flat_ground") + ".world")

    # Nearly weightless until the legs are under control.
    #
    # Between insertion and the leg controller activating, nothing holds the
    # leg joints, and how long that lasts in SIM time depends on how fast the
    # machine runs. In effort mode it decided whether the robot stood: with the
    # Gazebo window open it did, headless it was on its side in 6 runs of 6.
    # So the world is loaded from a copy with gravity 0.3 m/s^2, and `weight_on`
    # below restores it as soon as the leg controller is active. Not exactly
    # zero: weightless, any push sends the robot drifting off, while at 0.3 it
    # stays on its feet and joint friction alone holds the legs.
    # zero_g_start:=false goes back to the old behaviour. Off by default for
    # the trajectory controller, whose stand-up was never part of this.
    zero_g = _arg("zero_g_start",
                  "false" if _arg("legs_controller", "trajectory") == "trajectory"
                  else "true").lower() in ("true", "1", "yes")
    if zero_g:
        with open(world_file) as f:
            text, n = re.subn(r"(<world\b[^>]*>)",
                              r"\1\n    <gravity>0 0 -0.3</gravity>", f.read(), count=1)
        if n != 1 or text.count("<gravity>") != 1:
            raise RuntimeError(world_file + ": cannot zero gravity - expected one "
                               "<world> and no <gravity>; use zero_g_start:=false")
        tmp = tempfile.NamedTemporaryFile("w", prefix="b2_zero_g_",
                                          suffix=".world", delete=False)
        tmp.write(text)
        tmp.close()
        world_file = tmp.name

    rviz_file = os.path.join(desc_share, "rviz",
                             _arg("rviz_config", "view_robot") + ".rviz")
    gazebo_params = os.path.join(bringup_share, "config", "gazebo_params.yaml")

    # Which controller drives the legs.
    #   trajectory      - joint_trajectory_controller, for posed moves and
    #                     FollowJointTrajectory goals. The default.
    #   group_position  - leg_position_controller, a streaming interface, for
    #                     the gait. Use it with gait.gait:=crawl.
    #   effort          - joint_group_effort_controller: the gait computes
    #                     TORQUES instead, with the joint impedance law in
    #                     gait_controller.py. This is the only setting in which
    #                     the legs are compliant and can share a load, so it is
    #                     the only one in which a trot or an attitude
    #                     controller has anything to work with.
    #                     navigation.launch.py asks for this one.
    # The first two claim the same position interfaces, so those two are one
    # or the other; effort claims a different interface entirely.
    legs_controller = _arg("legs_controller", "trajectory")
    if legs_controller not in ("trajectory", "group_position", "effort"):
        raise RuntimeError(
            "legs_controller must be 'trajectory', 'group_position' or "
            f"'effort', not {legs_controller!r}")

    # Soften the leg joints' dry friction for torque control - see the comment
    # on fric_scale in unitree_b2.urdf.xacro. 32 Nm of stiction about a hip
    # roll is nothing to a position loop at kp 5000 and a wall to a torque
    # controller whose whole hip authority is a few tens of Nm.
    #
    # LEFT AT 1.0 for effort too, after measuring it. The hip stiction does
    # cost the torque controller tracking - it has to spend 32 Nm before the
    # joint moves at all - but softening it to 0.1 removed the one thing
    # protecting the limp window, and the robot splayed onto its side before a
    # controller existed. The window is closed a different way now (see
    # zero_g_start above), and the hip is given more gain instead. Lower this to watch the sway work properly, and expect the
    # bring-up to get less reliable.
    fric_scale = _arg("fric_scale", "1.0")

    # The URDF is built HERE, in Python, and flattened - not with Command().
    #
    # gazebo_ros2_control 0.4.10 hands the URDF to its own node as a command
    # line parameter override, literally
    #     --param robot_description:=<?xml version="1.0" ?> ...
    # and rcl cannot parse that rule when the value spans lines. The plugin
    # then dies with "parser error Couldn't parse parameter override rule",
    # no controller_manager ever starts, and every `ros2 control` call sits
    # there repeating "waiting for service /controller_manager/..." - which
    # looks like a controller problem and is nothing of the kind. The xacro
    # header comment appearing in the middle of the error is the clue.
    #
    # Stripping the comments and collapsing the whitespace makes the whole
    # URDF a single line, which that parser can swallow. Whitespace outside
    # attribute values carries no meaning in a URDF, so nothing is lost.
    urdf = xacro.process_file(
        xacro_file,
        mappings={
            "use_mesh": _arg("use_mesh", "true"),
            "use_arm": _arg("use_arm", "true"),
            "use_gazebo": "true",
            "use_ros2_control": "true",
            "sim_mode": "gazebo",
            "fric_scale": fric_scale,
            # One command interface on the leg joints, matching the controller
            # that will claim it. Offering both killed gzserver on the mode
            # switch - see ros2_control.xacro.
            "legs_iface": "effort" if legs_controller == "effort" else "position",
        },
    ).toxml()
    urdf = re.sub(r"<!--.*?-->", "", urdf, flags=re.S)
    urdf = re.sub(r"\s+", " ", urdf).strip()

    # Point the meshes at absolute file:// paths, here, rather than leaving
    # package:// for Gazebo to puzzle out.
    #
    # gz sdf rewrites package://unitree_b2_description/... as
    # model://unitree_b2_description/..., which only resolves through
    # GAZEBO_MODEL_PATH - and that arrives empty, so gzclient logs
    # "[Err] [Visual.cc:2956] No mesh specified" per link and the robot is
    # invisible while still colliding and publishing sensor data.
    #
    # Setting GAZEBO_MODEL_PATH to the ament share directory does fix the
    # meshes and breaks something worse: Gazebo treats every subdirectory
    # there - ament_index, colcon-core - as a model, finds no model.config,
    # and falls back to fetching them from models.gazebosim.org. With no
    # network each lookup blocks, gzserver never finishes loading the world,
    # /spawn_entity is never advertised, and spawn_entity dies on
    # "Was Gazebo started with GazeboRosFactory?" - blaming a plugin that
    # was loaded all along. file:// needs no search path and no database.
    urdf = urdf.replace("package://unitree_b2_description/",
                        "file://" + desc_share + "/")
    if "\n" in urdf:
        raise RuntimeError("URDF still contains newlines; the plugin will reject it")

    # Every real comment was stripped above, so a surviving "-->" - escaped
    # to "--&gt;" by the XML writer - means a malformed comment leaked its
    # text into the document as element content. That is still valid XML, so
    # xacro and check_urdf both pass it happily; what fails is gzserver,
    # which gets the prose on its --param command line and reports
    #     parser error Couldn't parse parameter override rule
    # then carries on without a controller manager. The robot spawns, looks
    # fine, and no controller ever loads. Catch it here instead.
    if "--&gt;" in urdf or "-->" in urdf:
        raise RuntimeError(
            "URDF contains a stray '-->': a comment in the xacro is "
            "malformed and its text has leaked into the document")

    robot_description = {"robot_description": urdf}

    # Deliberately NO GAZEBO_MODEL_PATH and NO GAZEBO_RESOURCE_PATH here.
    # The mesh URIs were rewritten to absolute file:// paths above, so
    # Gazebo needs neither a search path nor its model database. Both
    # variables were tried and both caused worse failures than the one they
    # fixed - see the notes above and in flat_ground.world.

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory("gazebo_ros"), "launch", "gazebo.launch.py")
        ),
        # Do NOT start paused to protect the controller handover.
        # gazebo_ros2_control drives the controller manager from the world
        # update event, so with physics paused that loop never runs: every
        # controller loads, configures, and then sits INACTIVE forever. The
        # robot is limp when time finally starts and goes down anyway. The
        # handover is made safe by spawning folded instead - see below.
        #
        # publish_rate on /clock is raised from its default of 10 Hz.
        # Every node here runs on sim time, and an rclpy timer on sim time
        # cannot tick faster than the clock driving it. At the default the
        # gait controller asked for 200 Hz and got 3.7 Hz, with gaps of half
        # a second - far too coarse to put a foot down deliberately, so the
        # robot stood there rocking instead of walking. Nothing logs this;
        # the node simply runs slowly.
        launch_arguments={"world": world_file, "verbose": "true",
                          "params_file": gazebo_params}.items(),
    )

    rsp = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        output="screen",
        parameters=[robot_description, {"use_sim_time": True}],
    )

    # spawn_entity waits 30 s for /spawn_entity by default, and on a slower
    # machine - a VM, WSL, a cold Gazebo cache - gzserver is not up by then.
    # The spawn exits 1, the world stays empty, and the only clue is
    # "Was Gazebo started with GazeboRosFactory?", which points at the wrong
    # thing entirely: the factory plugin IS loaded, it just is not listening
    # yet. Give it a real timeout and start it after Gazebo has had a moment.
    spawn = Node(
        package="gazebo_ros",
        executable="spawn_entity.py",
        # -z is the height of the model ORIGIN, and this model's root is
        # base_footprint, which is fixed 0.50 m BELOW base_link and is the
        # ground plane of a robot standing in stand_pitch / stand_knee -
        # exactly the pose ros2_control starts the joints in. So 0.05 is a
        # 5 cm drop onto the feet, with nothing else near the ground.
        #
        # The old 0.62 was a base_link height applied to a base_footprint
        # origin: it dropped the robot 0.62 m and it toppled every run.
        arguments=["-topic", "robot_description", "-entity", "unitree_b2",
                   # Feet sit level with base_footprint in the stance, so this
                   # is just enough clearance not to insert them touching the
                   # ground plane.
                   #
                   # 0.28 was tried, on the theory that the joints are briefly
                   # at zero when the model is inserted - legs straight, feet
                   # 0.236 m below base_footprint - and were being buried and
                   # fired out by the contact solver. Measured over repeated
                   # runs, 0.05 and 0.28 both stood up about two times in
                   # three, so burial is not what was happening: the real
                   # culprit was the gait easing open loop before the leg
                   # controller was listening. A low spawn is kept because it
                   # adds no drop energy and leaves the robot near the origin.
                   "-z", _arg("spawn_z", "0.05"), "-timeout", "180"],
        output="screen",
    )

    # controller_manager's own spawner, not `ros2 control load_controller`.
    #
    # The bare CLI call waits forever for /controller_manager and never gives
    # up, so a launch that failed for any other reason leaves those processes
    # alive. When the NEXT launch brings a manager up, the orphans from the
    # last one pounce first, and the new run's own loads fail with
    #     A controller named 'joint_state_broadcaster' was already loaded
    # which reads like a controller fault and is really a stale process from
    # minutes ago. The spawner has a bounded timeout and exits.
    def spawner(name):
        return Node(
            package="controller_manager", executable="spawner",
            arguments=[name, "--controller-manager", "/controller_manager",
                       "--controller-manager-timeout", "120"],
            output="screen",
        )

    load_jsb = spawner("joint_state_broadcaster")
    load_imu = spawner("imu_sensor_broadcaster")
    load_jtc = spawner({"trajectory": "joint_trajectory_controller",
                        "group_position": "leg_position_controller",
                        "effort": "joint_group_effort_controller"}[legs_controller])
    # The arm needs its controllers too, and not just so it can be driven.
    # arm_controller and gripper_controller were configured in
    # controllers.yaml but never spawned, so nothing claimed the arm's eight
    # joints and gazebo_ros2_control left them free. A 700 mm manipulator
    # then flopped about under gravity and dragged the whole robot onto its
    # back - every run settled at roll -2.17 rad - which looked like a
    # legs-or-spawn-height problem and was neither.
    # The gait, and the odom -> base_footprint transform Nav2 needs. Both are
    # only meaningful when the legs are on the streaming controller.
    gait = Node(
        package="unitree_b2_bringup", executable="gait_controller.py",
        name="gait_controller", output="screen",
        # Anything the gait declares can be overridden from the command line as
        # gait.<name>:=<value>, e.g. gait.balance:=false to take the attitude
        # feedback out of the loop. Tuning a controller by rebuilding the
        # workspace between attempts is how an afternoon disappears.
        #
        # control_mode follows legs_controller, because the two have to agree:
        # the node publishes to that controller's command topic, waits for it
        # by name before standing up, and decides whether the twelve numbers
        # are angles or torques. An explicit gait.control_mode:= still wins,
        # which is how you find out what a mismatch does.
        parameters=[{"use_sim_time": True},
                    {"control_mode": ("impedance" if legs_controller == "effort"
                                      else "position")},
                    _gait_overrides()],
    )
    odom_tf = Node(
        package="unitree_b2_bringup", executable="odom_tf.py",
        name="odom_tf", output="screen",
        parameters=[{"use_sim_time": True}],
    )

    load_arm = spawner("arm_controller")
    load_grip = spawner("gripper_controller")

    # Stand up. The robot spawns folded on the ground, so this is what puts
    # it on its feet - over 3 s, slowly enough not to launch itself.
    leg_names = [f"{leg}_{part}_joint"
                 for leg in ("FL", "FR", "RL", "RR")
                 for part in ("hip", "thigh", "calf")]
    stand_pos = [0.0, 0.78, -1.56] * 4
    stand = ExecuteProcess(
        cmd=["ros2", "topic", "pub", "--once",
             "/joint_trajectory_controller/joint_trajectory",
             "trajectory_msgs/msg/JointTrajectory",
             "{joint_names: [" + ", ".join(leg_names) + "], "
             "points: [{positions: [" + ", ".join(str(p) for p in stand_pos) + "], "
             "time_from_start: {sec: 3, nanosec: 0}}]}"],
        output="screen",
    )


    rviz = Node(
        package="rviz2", executable="rviz2", name="rviz2",
        arguments=["-d", rviz_file],
        parameters=[{"use_sim_time": True}],
        output="screen",
    )

    # auto_stand:=false leaves the robot folded on the ground with every
    # controller active. That is the state to test from when something is
    # throwing the robot across the world, because it separates "the stand
    # command does it" from "it happens regardless".
    # rviz:=false when something else owns the RViz window - navigation.launch.py
    # opens its own, with the map, costmap and path displays this one lacks.
    # Two RViz instances on one X display is not an error, but it is two
    # copies of a heavy renderer competing with Gazebo for the GPU, and
    # Gazebo here is already running at a real-time factor of about 0.2.
    # It says so with gazebo_rviz:=false, which is about this window only.
    want_rviz = _arg("gazebo_rviz", _arg("rviz", "true"))
    stand_then = [rviz] if want_rviz.lower() in ("true", "1", "yes") else []
    # With the gait controller driving the legs there is nothing to stand up:
    # gait_controller.py eases into the stance itself, and this trajectory
    # would be published to a controller that is not even active.
    auto_stand = _arg("auto_stand",
                      "true" if legs_controller == "trajectory" else "false")
    if auto_stand.lower() in ("true", "1", "yes"):
        if legs_controller != "trajectory":
            raise RuntimeError(
                "auto_stand needs legs_controller:=trajectory; the gait "
                "controller stands the robot up on its own")
        stand_then.append(TimerAction(period=3.0, actions=[stand]))

    # The whole startup chain, which differs between the two leg controllers.
    #
    # Common rule: a joint no controller has claimed is LIMP, so claim things
    # in order of what can fall over. The arm matters as much as the legs - a
    # limp 700 mm manipulator flopping under gravity dragged the robot onto
    # its side at roll -1.60 before anything asked it to move. The
    # broadcasters only read, so they can wait.
    if legs_controller == "trajectory":
        # joint_trajectory_controller holds whatever pose it finds when it
        # activates, so the sooner it activates the less the robot has sagged.
        chain = [load_jtc, load_arm, load_grip, load_jsb, load_imu]
        extras = []
    else:
        # Neither streaming controller holds anything of its own - both are
        # plain forward controllers - so the gait node is their only source of
        # commands, and the order here is set entirely by what that node needs.
        #
        # The failure mode on activation differs between them, and effort is
        # the gentler one. An unfed leg_position_controller drives every joint
        # to ZERO, which snaps the legs straight and flips the robot; an unfed
        # joint_group_effort_controller commands zero TORQUE, which is simply
        # limp - the robot sags where it stands. So the ordering below is
        # strictly necessary for position and merely good practice for effort,
        # and it is the same ordering either way.
        #
        # joint_state_broadcaster must come FIRST, which is the opposite of
        # the trajectory case. The gait's first command has to be "hold where
        # you are", and it cannot know where that is without /joint_states.
        # Both other options were tried and both throw the robot:
        #   no command at all -> the controller drives every joint to zero,
        #     the legs snap straight and it flips onto its back (roll -3.14);
        #   the stance, published blind -> the robot has sagged while limp, so
        #     activation applies a ~1 rad error at kp 5000, the legs snap from
        #     collapsed to straight and catapult it off the floor to z = 0.6.
        # joint_state_broadcaster FIRST, unlike the trajectory case, because
        # the gait node has to know where the legs ARE before it commands
        # them. The alternative was tried - legs first, to shorten the limp
        # window, with the gait falling back to the pose the model was
        # inserted in - and it fails exactly as predicted: the robot sags
        # during the window, the fallback pose no longer matches it, and
        # easing to the stance from a pose 0.2 rad out at kp 5000 throws it.
        # The log says so plainly: "active but no /joint_states - easing from
        # the spawn pose instead", and the robot ended on its side 2.4 m away.
        #
        # The 1.6 s of extra limp time this costs is what hold_joints in
        # controllers.yaml is for.
        #
        # Effort mode briefly spawned the legs first, to shorten the limp
        # window. That was wrong: until /joint_states arrives the torque law
        # has no feedback at all, so the robot stood on open-loop torque for
        # over a second and usually fell. zero_g_start removes the limp window
        # instead, so both modes can wait for measurements.
        chain = [load_jsb, load_jtc, load_arm, load_grip, load_imu]
        extras = [gait, odom_tf]

    leg_startup = list(extras)
    leg_startup.append(
        RegisterEventHandler(OnProcessExit(target_action=spawn,
                                           on_exit=[chain[0]])))
    weight_on = ExecuteProcess(cmd=["gz", "physics", "-g", "0,0,-9.8"],
                               output="screen")
    for prev, nxt in zip(chain, chain[1:]):
        then = [nxt, weight_on] if zero_g and prev is load_jtc else [nxt]
        leg_startup.append(
            RegisterEventHandler(OnProcessExit(target_action=prev, on_exit=then)))
    # Only if there is actually something to run afterwards. With no RViz
    # and no auto_stand - which is exactly how navigation.launch.py includes
    # this file - stand_then is empty, and registering a handler with an empty
    # on_exit makes launch itself throw before anything starts at all:
    # "'OnProcessExit' object has no attribute '_OnActionEventBase__on_event'".
    if stand_then:
        leg_startup.append(
            RegisterEventHandler(OnProcessExit(target_action=chain[-1],
                                               on_exit=stand_then)))

    return LaunchDescription([
        DeclareLaunchArgument("use_mesh", default_value="true"),
        gazebo,
        rsp,
        TimerAction(period=8.0, actions=[spawn]),
        # One spawner at a time. Starting them together was tried and is
        # worse: they race on switch_controller, one wins and the rest come
        # up INACTIVE - the leg controller among them - so the legs stay limp
        # and the robot settles flat on its belly, level and 0.39 m low,
        # which reads nothing like a controller fault.
        *leg_startup,
    ])
