cmake_minimum_required(VERSION 3.8)
project(laser_scan_merger)

# Default to C99
if(NOT CMAKE_C_STANDARD)
  set(CMAKE_C_STANDARD 99)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

# Default to C++20
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 20)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()

# find dependencies
find_package(ament_cmake_auto REQUIRED)
ament_auto_find_build_dependencies()

# build
set(COMPONENT_NAME component_${PROJECT_NAME})
ament_auto_add_library(${COMPONENT_NAME} SHARED src/laser_scan_merger.cpp)
rclcpp_components_register_nodes(${COMPONENT_NAME} "util::LaserScanMerger")

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # Formatting is enforced with clang-format (Google style, see .clang-format
  # and the format job in .github/workflows/ci.yml). uncrustify's ROS style
  # contradicts that style on almost every line, so it is not run.
  list(APPEND AMENT_LINT_AUTO_EXCLUDE ament_cmake_uncrustify)
  ament_lint_auto_find_test_dependencies()

  find_package(ament_cmake_gtest REQUIRED)
  ament_auto_add_gtest(test_laser_scan_merger test/test_laser_scan_merger.cpp)
endif()

# Installs the library, include/ and the share/ directories users need.
# test/ is deliberately not installed: it holds the demo rosbag submodule.
ament_auto_package(INSTALL_TO_SHARE config launch rviz)
