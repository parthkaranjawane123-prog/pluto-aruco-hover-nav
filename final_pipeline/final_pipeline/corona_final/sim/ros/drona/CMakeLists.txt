cmake_minimum_required(VERSION 3.8)
project(drona)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)

# custom messages: drona/msg/ControlState, drona/msg/PIDGains
rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/ControlState.msg"
  "msg/PIDGains.msg"
  DEPENDENCIES std_msgs
)

# AprilTag pose pipeline scripts (side by side in lib/drona: they import apriltag_pose_bridge)
install(PROGRAMS
  scripts/apriltag_pose_bridge.py
  scripts/apriltag_pose_cm.py
  scripts/apriltag_pose_overlay.py
  DESTINATION lib/${PROJECT_NAME}
)

# AprilTag pose pipeline: launch/apriltag.launch.py + apriltag_ros parameters
install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})

ament_package()
