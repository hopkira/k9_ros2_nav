cmake_minimum_required(VERSION 3.8)
project(k9_ros2_nav)
find_package(ament_cmake REQUIRED)
install(FILES
  commissioning/ld06_bringup/ld06.launch.py
  commissioning/ld06_bringup/ld06_filter.launch.py
  commissioning/ld06_bringup/filter_scan.py
  commissioning/ld06_bringup/ld06.yaml
  DESTINATION share/${PROJECT_NAME}/launch)
install(DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME})

install(DIRECTORY commissioning/oak_bringup/
  DESTINATION share/${PROJECT_NAME}/oak
  FILES_MATCHING PATTERN "*.py" PATTERN "*.yaml")

install(PROGRAMS
  commissioning/motion/k9_move_test.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME logo
)
install(PROGRAMS
  commissioning/motion/stopping_dist.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME stop_dist
)
install(PROGRAMS
  commissioning/motion/floor_stop.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME floor_stop
)
install(PROGRAMS scripts/watch_handover.py DESTINATION lib/${PROJECT_NAME} RENAME watch_handover)
install(PROGRAMS scripts/drive_safety_gate.py DESTINATION lib/${PROJECT_NAME} RENAME drive_safety_gate)
ament_package()
