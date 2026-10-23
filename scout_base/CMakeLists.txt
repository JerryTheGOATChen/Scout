cmake_minimum_required(VERSION 3.8)
project(scout_base)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
set(CMAKE_CXX_STANDARD 17)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(scout_interfaces REQUIRED)

include_directories(include)

# protocol, motor model and serial port: no ROS, shared by the nodes and scout_hw
add_library(scout_base_core STATIC src/protocol.cpp src/motor_model.cpp src/serial_port.cpp)

add_executable(base_bridge src/base_bridge_node.cpp)
target_link_libraries(base_bridge scout_base_core)
ament_target_dependencies(base_bridge rclcpp geometry_msgs nav_msgs sensor_msgs std_msgs
  tf2_ros scout_interfaces)

add_executable(imu_node src/imu_node.cpp src/imu_drivers.cpp)
ament_target_dependencies(imu_node rclcpp sensor_msgs scout_interfaces)

add_executable(motor_calibration src/motor_calibration.cpp)
ament_target_dependencies(motor_calibration rclcpp nav_msgs std_msgs)

add_executable(scout_hw src/hw_tool.cpp)
target_link_libraries(scout_hw scout_base_core)

install(TARGETS base_bridge imu_node motor_calibration scout_hw
  DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_protocol test/test_protocol.cpp)
  target_link_libraries(test_protocol scout_base_core)
endif()

ament_package()
