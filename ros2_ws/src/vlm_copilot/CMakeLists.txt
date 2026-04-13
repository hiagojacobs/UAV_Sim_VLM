cmake_minimum_required(VERSION 3.8)
project(vlm_copilot)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(rclpy REQUIRED)

# Install the vlm_copilot Python package (importable modules)
ament_python_install_package(${PROJECT_NAME})

# Install executable scripts
install(PROGRAMS
  scripts/race_manager_node.py
  scripts/vlm_preplanner_node.py
  scripts/vlm_prompt_cli.py
  scripts/vlm_race_advisor_node.py
  scripts/vlm_indoor_advisor_node.py
  scripts/vlm_debug_node.py
  DESTINATION lib/${PROJECT_NAME}
)

# Install config and launch files
install(DIRECTORY
  config
  launch
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
