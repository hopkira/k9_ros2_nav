cmake_minimum_required(VERSION 3.8)
project(k9_ros2_nav)
find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(nav2_core REQUIRED)
find_package(nav2_costmap_2d REQUIRED)
find_package(nav2_smac_planner REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(angles REQUIRED)
find_package(nav2_regulated_pure_pursuit_controller REQUIRED)
find_package(nav2_util REQUIRED)
find_package(std_msgs REQUIRED)
find_package(tf2 REQUIRED)
# Expose the same motion profile to the simulation evaluator as to the Logo CLI.
ament_python_install_module(commissioning/motion/k9_move_test.py)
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
  commissioning/ld06_bringup/filter_scan.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME ld06_filter
)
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
install(PROGRAMS scripts/follow_controller.py DESTINATION lib/${PROJECT_NAME} RENAME follow_controller)
install(FILES scripts/follow_control.py DESTINATION lib/${PROJECT_NAME})
install(PROGRAMS scripts/collision_scan_filter.py DESTINATION lib/${PROJECT_NAME} RENAME collision_scan_filter)
install(PROGRAMS scripts/follow_target_provider.py DESTINATION lib/${PROJECT_NAME} RENAME follow_target_provider)
install(FILES scripts/follow_target_fusion.py DESTINATION lib/${PROJECT_NAME})
install(PROGRAMS scripts/drive_safety_gate.py DESTINATION lib/${PROJECT_NAME} RENAME drive_safety_gate)
# Link namespaced targets when the distro exports them (Lyrical), otherwise
# fall back to the plain library names exported by Jazzy.
function(k9_link_compat target)
  foreach(pair IN LISTS ARGN)
    string(REPLACE "|" ";" names "${pair}")
    list(GET names 0 imported)
    list(LENGTH names name_count)
    if(NOT "${imported}" STREQUAL "" AND TARGET ${imported})
      target_link_libraries(${target} ${imported})
    elseif(name_count GREATER 1)
      list(GET names 1 fallback)
      if(NOT "${fallback}" STREQUAL "" AND TARGET ${fallback})
        target_link_libraries(${target} ${fallback})
      endif()
    endif()
  endforeach()
endfunction()

add_library(k9_safe_lattice_planner SHARED src/safe_lattice_planner.cpp)
target_compile_features(k9_safe_lattice_planner PUBLIC cxx_std_17)
target_include_directories(k9_safe_lattice_planner PRIVATE
  ${angles_INCLUDE_DIRS} ${geometry_msgs_INCLUDE_DIRS} ${nav_msgs_INCLUDE_DIRS}
  ${nav2_core_INCLUDE_DIRS} ${nav2_costmap_2d_INCLUDE_DIRS}
  ${nav2_smac_planner_INCLUDE_DIRS} ${pluginlib_INCLUDE_DIRS}
  ${rclcpp_INCLUDE_DIRS} ${tf2_INCLUDE_DIRS})
k9_link_compat(k9_safe_lattice_planner
  "geometry_msgs::geometry_msgs|geometry_msgs"
  "nav_msgs::nav_msgs|nav_msgs"
  "nav2_core::nav2_core|"
  "nav2_costmap_2d::nav2_costmap_2d_core|nav2_costmap_2d_core"
  "nav2_smac_planner::nav2_smac_planner_lattice|nav2_smac_planner_lattice"
  "nav2_smac_planner::nav2_smac_planner|nav2_smac_planner"
  "pluginlib::pluginlib|pluginlib"
  "rclcpp::rclcpp|rclcpp"
  "tf2::tf2|tf2")
# Jazzy exports library paths in package variables rather than imported targets.
target_link_libraries(k9_safe_lattice_planner
  ${geometry_msgs_LIBRARIES} ${nav_msgs_LIBRARIES}
  ${nav2_costmap_2d_LIBRARIES} ${nav2_smac_planner_LIBRARIES}
  ${pluginlib_LIBRARIES} ${rclcpp_LIBRARIES} ${tf2_LIBRARIES})
install(TARGETS k9_safe_lattice_planner DESTINATION lib)
pluginlib_export_plugin_description_file(nav2_core safe_lattice_plugin.xml)

add_library(k9_safe_pure_pursuit SHARED src/k9_safe_pure_pursuit.cpp)
target_compile_features(k9_safe_pure_pursuit PUBLIC cxx_std_17)
target_include_directories(k9_safe_pure_pursuit PRIVATE
  ${angles_INCLUDE_DIRS} ${geometry_msgs_INCLUDE_DIRS} ${nav_msgs_INCLUDE_DIRS}
  ${nav2_core_INCLUDE_DIRS} ${nav2_costmap_2d_INCLUDE_DIRS}
  ${nav2_regulated_pure_pursuit_controller_INCLUDE_DIRS}
  ${nav2_util_INCLUDE_DIRS} ${pluginlib_INCLUDE_DIRS}
  ${rclcpp_INCLUDE_DIRS} ${std_msgs_INCLUDE_DIRS} ${tf2_INCLUDE_DIRS})
k9_link_compat(k9_safe_pure_pursuit
  "angles::angles|angles"
  "geometry_msgs::geometry_msgs|geometry_msgs"
  "nav_msgs::nav_msgs|nav_msgs"
  "nav2_core::nav2_core|"
  "nav2_costmap_2d::nav2_costmap_2d_core|nav2_costmap_2d_core"
  "nav2_regulated_pure_pursuit_controller::nav2_regulated_pure_pursuit_controller|nav2_regulated_pure_pursuit_controller"
  "nav2_util::nav2_util_core|nav2_util_core"
  "pluginlib::pluginlib|pluginlib"
  "rclcpp::rclcpp|rclcpp"
  "std_msgs::std_msgs|std_msgs"
  "tf2::tf2|tf2")
target_link_libraries(k9_safe_pure_pursuit
  ${angles_LIBRARIES} ${geometry_msgs_LIBRARIES} ${nav_msgs_LIBRARIES}
  ${nav2_costmap_2d_LIBRARIES}
  ${nav2_regulated_pure_pursuit_controller_LIBRARIES}
  ${nav2_util_LIBRARIES} ${pluginlib_LIBRARIES} ${rclcpp_LIBRARIES}
  ${std_msgs_LIBRARIES} ${tf2_LIBRARIES})
install(TARGETS k9_safe_pure_pursuit DESTINATION lib)
pluginlib_export_plugin_description_file(nav2_core safe_controller_plugin.xml)
ament_package()
