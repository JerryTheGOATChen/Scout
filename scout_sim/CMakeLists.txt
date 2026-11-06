cmake_minimum_required(VERSION 3.8)
project(scout_sim)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
set(CMAKE_CXX_STANDARD 17)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(rosgraph_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(scout_firmware REQUIRED)
find_package(scout_interfaces REQUIRED)
find_package(yaml-cpp REQUIRED)

include_directories(include)

add_library(sim_world STATIC src/world.cpp)
target_link_libraries(sim_world yaml-cpp)

# the real firmware logic, linked straight in: the simulator drives the same
# code the Uno runs
add_executable(sim_node src/sim_node.cpp)
target_link_libraries(sim_node sim_world scout_firmware::scout_fw_core yaml-cpp)
ament_target_dependencies(sim_node rclcpp builtin_interfaces geometry_msgs nav_msgs
  rosgraph_msgs sensor_msgs std_msgs visualization_msgs tf2_ros)

add_executable(evaluate src/evaluate.cpp)
target_link_libraries(evaluate sim_world yaml-cpp)
ament_target_dependencies(evaluate rclcpp nav_msgs sensor_msgs std_msgs tf2_ros
  scout_interfaces visualization_msgs geometry_msgs)

add_executable(odom_check src/odom_check.cpp)
ament_target_dependencies(odom_check rclcpp geometry_msgs nav_msgs std_msgs)

install(TARGETS sim_node evaluate odom_check DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY worlds DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_world test/test_world.cpp)
  target_link_libraries(test_world sim_world)
  target_compile_definitions(test_world PRIVATE WORLDS_DIR="${CMAKE_CURRENT_SOURCE_DIR}/worlds")
endif()

ament_package()
