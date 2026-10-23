cmake_minimum_required(VERSION 3.8)
project(scout_mission)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
set(CMAKE_CXX_STANDARD 17)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(slam_toolbox REQUIRED)
find_package(scout_interfaces REQUIRED)
find_package(yaml-cpp REQUIRED)
find_package(ZLIB REQUIRED)

include_directories(include)

add_library(mission_util STATIC src/classify.cpp src/png.cpp)
ament_target_dependencies(mission_util scout_interfaces)
target_link_libraries(mission_util ZLIB::ZLIB)

add_executable(safety_supervisor src/safety_supervisor_node.cpp)
target_link_libraries(safety_supervisor mission_util)
ament_target_dependencies(safety_supervisor rclcpp geometry_msgs nav_msgs sensor_msgs std_msgs
  tf2_ros scout_interfaces)

add_executable(mission_manager src/mission_manager_node.cpp)
target_link_libraries(mission_manager mission_util yaml-cpp)
ament_target_dependencies(mission_manager rclcpp rclcpp_action geometry_msgs nav2_msgs nav_msgs
  sensor_msgs std_msgs std_srvs tf2_ros slam_toolbox scout_interfaces)

add_executable(nav_starter src/nav_starter_node.cpp)
ament_target_dependencies(nav_starter rclcpp nav2_msgs tf2_ros)

install(TARGETS safety_supervisor mission_manager nav_starter DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_classify test/test_classify.cpp)
  target_link_libraries(test_classify mission_util)
  ament_add_gtest(test_png test/test_png.cpp)
  target_link_libraries(test_png mission_util)
endif()

ament_package()
