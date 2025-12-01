cmake_minimum_required(VERSION 3.8)
project(ibus_bridge)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(diagnostic_msgs REQUIRED)
find_package(rcl_interfaces REQUIRED)

# Create executable
add_executable(ibus_bridge_node
  src/ibus_bridge_node.cpp
  src/ibus_parser.cpp
)

# Include directories
target_include_directories(ibus_bridge_node PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)

# Dependencies
ament_target_dependencies(ibus_bridge_node
  rclcpp
  std_msgs
  diagnostic_msgs
  rcl_interfaces
)

# Install targets
install(TARGETS
  ibus_bridge_node
  DESTINATION lib/${PROJECT_NAME}
)

# Install launch files
install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}/
)

# Install config files
install(FILES
  ibus_bridge_config.yaml
  DESTINATION share/${PROJECT_NAME}/
)

# Install include files
install(DIRECTORY include/
  DESTINATION include
)

# Test dependencies
if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()






