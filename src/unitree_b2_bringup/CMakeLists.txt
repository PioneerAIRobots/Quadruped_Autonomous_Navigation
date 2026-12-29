cmake_minimum_required(VERSION 3.8)
project(unitree_b2_bringup)

find_package(ament_cmake REQUIRED)

install(
  DIRECTORY launch config worlds
  DESTINATION share/${PROJECT_NAME}
)

install(
  PROGRAMS
    scripts/play_trajectory.py
    scripts/gait_controller.py
    scripts/odom_tf.py
    scripts/low_obstacles.py
    scripts/object_detector.py
    scripts/pick_place.py
    scripts/imp_check.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
