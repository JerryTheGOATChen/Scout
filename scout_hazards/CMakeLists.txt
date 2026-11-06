cmake_minimum_required(VERSION 3.8)
project(scout_hazards)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(nav2_costmap_2d REQUIRED)
find_package(pluginlib REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(scout_interfaces REQUIRED)
find_package(Eigen3 REQUIRED)

include_directories(include)

add_library(hazard_map STATIC src/hazard_map.cpp)
set_target_properties(hazard_map PROPERTIES POSITION_INDEPENDENT_CODE ON)

add_library(mirror_tracker STATIC src/mirror_tracker.cpp)
target_include_directories(mirror_tracker PUBLIC ${EIGEN3_INCLUDE_DIRS})
set_target_properties(mirror_tracker PROPERTIES POSITION_INDEPENDENT_CODE ON)

add_library(scout_hazard_layer SHARED src/hazard_layer.cpp)
ament_target_dependencies(scout_hazard_layer rclcpp nav2_costmap_2d pluginlib sensor_msgs tf2_ros)
pluginlib_export_plugin_description_file(nav2_costmap_2d hazard_layer.xml)

add_executable(hazard_mapper src/hazard_mapper_node.cpp)
target_link_libraries(hazard_mapper hazard_map)
ament_target_dependencies(hazard_mapper rclcpp sensor_msgs geometry_msgs visualization_msgs
  std_srvs tf2_ros scout_interfaces)

add_executable(mirror_filter src/mirror_filter_node.cpp)
target_link_libraries(mirror_filter mirror_tracker)
ament_target_dependencies(mirror_filter rclcpp sensor_msgs geometry_msgs visualization_msgs tf2_ros)

install(TARGETS scout_hazard_layer
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)
install(TARGETS hazard_mapper mirror_filter DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_hazard_map test/test_hazard_map.cpp)
  target_link_libraries(test_hazard_map hazard_map)
  ament_add_gtest(test_mirror_tracker test/test_mirror_tracker.cpp)
  target_link_libraries(test_mirror_tracker mirror_tracker)
endif()

ament_export_libraries(scout_hazard_layer)
ament_package()
