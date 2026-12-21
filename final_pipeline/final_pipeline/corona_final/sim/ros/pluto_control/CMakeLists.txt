cmake_minimum_required(VERSION 3.8)
project(pluto_control)

find_package(ament_cmake REQUIRED)

# build ONCE with --symlink-install: the installed scripts are links to these files,
# so edits to the .py files (and new tuned_gains.yaml) need NO rebuild
install(PROGRAMS
  control_sim.py
  state_estimator.py
  pid_controller.py
  auto_tuning.py
  check_error.py
  lqr.py
  altlaw.py
  lqr_swarm.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
