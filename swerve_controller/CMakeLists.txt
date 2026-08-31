cmake_minimum_required(VERSION 3.8)
project(swerve_controller)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(tf2_ros REQUIRED)

add_library(swerve_core
  src/dji_protocol.cpp
  src/pid.cpp
  src/swerve_kinematics.cpp
  src/swerve_module.cpp
)
target_include_directories(swerve_core
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
)

add_executable(swerve_controller_node src/swerve_controller_node.cpp)
target_link_libraries(swerve_controller_node swerve_core)
ament_target_dependencies(swerve_controller_node
  geometry_msgs
  nav_msgs
  rclcpp
  tf2_ros
)

install(
  DIRECTORY include/
  DESTINATION include
)
install(
  DIRECTORY config launch
  DESTINATION share/${PROJECT_NAME}
)
install(
  FILES README.md
  DESTINATION share/${PROJECT_NAME}
)
install(
  TARGETS swerve_core swerve_controller_node
  EXPORT export_swerve_core
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME}
  INCLUDES DESTINATION include
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()

  ament_add_gtest(test_swerve_core test/test_swerve_core.cpp)
  if(TARGET test_swerve_core)
    target_link_libraries(test_swerve_core swerve_core)
    target_include_directories(test_swerve_core PRIVATE include)
  endif()
endif()

ament_export_targets(export_swerve_core HAS_LIBRARY_TARGET)
ament_export_include_directories(include)
ament_package()
