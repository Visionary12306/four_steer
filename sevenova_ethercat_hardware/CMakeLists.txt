cmake_minimum_required(VERSION 3.8)
project(sevenova_ethercat_hardware)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(controller_interface REQUIRED)
find_package(forward_command_controller REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(realtime_tools REQUIRED)
find_package(std_msgs REQUIRED)

find_path(IGH_ECRT_INCLUDE_DIR
  NAMES ecrt.h
  HINTS /opt/etherlab/include /usr/local/include /usr/include)
find_library(IGH_ETHERCAT_LIBRARY
  NAMES ethercat
  HINTS /opt/etherlab/lib /usr/local/lib /usr/lib)

set(SEVENOVA_MASTER_SOURCE src/unavailable_master.cpp)
if(IGH_ECRT_INCLUDE_DIR AND IGH_ETHERCAT_LIBRARY)
  set(SEVENOVA_MASTER_SOURCE src/igh_master.cpp)
  set(SEVENOVA_HAS_IGH TRUE)
  message(STATUS "Building Sevenova hardware with IgH EtherCAT support")
else()
  set(SEVENOVA_HAS_IGH FALSE)
  message(WARNING
    "IgH ecrt.h/libethercat not found. The plugin will build, but real hardware activation will fail.")
endif()

add_library(${PROJECT_NAME} SHARED
  src/axis.cpp
  src/cia402.cpp
  src/sevenova_ethercat_system.cpp
  ${SEVENOVA_MASTER_SOURCE})

target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)

ament_target_dependencies(${PROJECT_NAME}
  hardware_interface
  pluginlib
  rclcpp
  rclcpp_lifecycle)

if(SEVENOVA_HAS_IGH)
  target_compile_definitions(${PROJECT_NAME} PRIVATE SEVENOVA_HAS_IGH=1)
  target_include_directories(${PROJECT_NAME} PRIVATE ${IGH_ECRT_INCLUDE_DIR})
  target_link_libraries(${PROJECT_NAME} ${IGH_ETHERCAT_LIBRARY})
endif()

pluginlib_export_plugin_description_file(hardware_interface sevenova_ethercat_hardware.xml)

add_library(sevenova_safety_controllers SHARED
  src/timed_velocity_controller.cpp)
target_include_directories(sevenova_safety_controllers PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
ament_target_dependencies(sevenova_safety_controllers
  controller_interface
  forward_command_controller
  pluginlib
  rclcpp
  rclcpp_lifecycle
  realtime_tools
  std_msgs)
pluginlib_export_plugin_description_file(
  controller_interface sevenova_safety_controllers.xml)

install(TARGETS ${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)
install(TARGETS sevenova_safety_controllers
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY config docs DESTINATION share/${PROJECT_NAME})
install(FILES
  README.md
  sevenova_ethercat_hardware.xml
  sevenova_safety_controllers.xml
  DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_axis test/test_axis.cpp)
  target_link_libraries(test_axis ${PROJECT_NAME})
  target_include_directories(test_axis PRIVATE include)

  ament_add_gtest(test_cia402 test/test_cia402.cpp)
  target_link_libraries(test_cia402 ${PROJECT_NAME})
  target_include_directories(test_cia402 PRIVATE include)

  ament_add_gtest(test_timed_velocity_controller test/test_timed_velocity_controller.cpp)
  target_link_libraries(test_timed_velocity_controller sevenova_safety_controllers)
  target_include_directories(test_timed_velocity_controller PRIVATE include)

  ament_add_gtest(test_sevenova_ethercat_system test/test_sevenova_ethercat_system.cpp)
  target_link_libraries(test_sevenova_ethercat_system ${PROJECT_NAME})
  target_include_directories(test_sevenova_ethercat_system PRIVATE include)
endif()

ament_export_include_directories(include)
ament_export_libraries(${PROJECT_NAME})
ament_export_dependencies(
  controller_interface
  forward_command_controller
  hardware_interface
  pluginlib
  rclcpp
  rclcpp_lifecycle
  realtime_tools
  std_msgs)
ament_package()
