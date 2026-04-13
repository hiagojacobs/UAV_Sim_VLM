cmake_minimum_required(VERSION 3.8)
project(vlm_mission)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# Find dependencies
find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(rclpy REQUIRED)

# Install Python modules
ament_python_install_package(${PROJECT_NAME})

# Install Python scripts
install(PROGRAMS
  scripts/qr_reader_node.py
  scripts/obstacle_detector_node.py
  scripts/mission_manager_node.py
  scripts/navigation_node.py
  scripts/sim_vio_bridge.py
  scripts/test_flight_node.py
  scripts/waypoint_mission_node.py
  scripts/param_config_node.py
  scripts/simple_move_node.py
  scripts/vision_detector_node.py
  scripts/digital_twin_node.py
  scripts/node_logger.py
  scripts/challenge_node.py
  scripts/cone_detector_node.py
  scripts/depth_avoidance_node.py
  scripts/test_menu_node.py
  DESTINATION lib/${PROJECT_NAME}
)

# Install launch files
install(DIRECTORY
  launch
  DESTINATION share/${PROJECT_NAME}
)

# Install config files
install(DIRECTORY
  config
  DESTINATION share/${PROJECT_NAME}
)

# Install mesh files (for RViz drone model)
install(DIRECTORY
  meshes
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
