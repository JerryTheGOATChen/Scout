cmake_minimum_required(VERSION 3.8)
project(scout_odometry)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(Eigen3 REQUIRED)

add_library(icp2d STATIC src/icp2d.cpp)
target_include_directories(icp2d PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include> ${EIGEN3_INCLUDE_DIRS})
set_target_properties(icp2d PROPERTIES POSITION_INDEPENDENT_CODE ON)

add_executable(laser_odometry src/laser_odometry_node.cpp)
target_link_libraries(laser_odometry icp2d)
ament_target_dependencies(laser_odometry rclcpp sensor_msgs nav_msgs geometry_msgs tf2 tf2_ros)

install(TARGETS laser_odometry DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_icp2d test/test_icp2d.cpp)
  target_link_libraries(test_icp2d icp2d)
  ament_add_gtest(test_motion_prior test/test_motion_prior.cpp)
  target_include_directories(test_motion_prior PRIVATE include)
endif()

ament_package()
