cmake_minimum_required(VERSION 3.8)
project(pluto_swarm)

find_package(ament_cmake REQUIRED)

# Build with --symlink-install: then editing scripts/ or config/ needs NO rebuild.
# The scripts sit side by side in lib/pluto_swarm ("import flow_plan" etc.).
install(PROGRAMS
  scripts/swarm_controller.py
  scripts/swarm_viz.py
  scripts/gcs_link_elq.py
  scripts/flow_plan.py
  scripts/flow.py
  scripts/smoothing.py
  scripts/waypoint_plan.py
  scripts/oscillation_plan.py
  scripts/oscillation_trajectory.py
  DESTINATION lib/${PROJECT_NAME}
)
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})

ament_package()
