cmake_minimum_required(VERSION 3.8)
project(scout_firmware CXX)

# Builds the Uno firmware's decision logic for the PC: a library the simulator
# links against, plus unit tests. The Arduino sketch itself is built with the
# Arduino IDE / arduino-cli / PlatformIO (see firmware/README.md).

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)

add_library(scout_fw_core SHARED scout_uno/src/core/fw_core.cpp)
target_include_directories(scout_fw_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/scout_uno/src>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>)
set_target_properties(scout_fw_core PROPERTIES CXX_STANDARD 11)

install(TARGETS scout_fw_core EXPORT export_scout_fw_core
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)
install(FILES scout_uno/src/core/fw_core.h DESTINATION include/${PROJECT_NAME}/core)
install(DIRECTORY scout_uno DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_fw_core test/test_fw_core.cpp scout_uno/src/core/fw_core.cpp)
  target_include_directories(test_fw_core PRIVATE scout_uno/src)
endif()

ament_export_targets(export_scout_fw_core HAS_LIBRARY_TARGET)
ament_package()
