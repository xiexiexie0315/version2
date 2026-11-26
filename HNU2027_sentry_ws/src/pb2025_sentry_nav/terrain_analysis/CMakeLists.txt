cmake_minimum_required(VERSION 3.5)
project(terrain_analysis)

# Default to C99
if(NOT CMAKE_C_STANDARD)
  set(CMAKE_C_STANDARD 99)
endif()

# Default to C++14
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 14)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

## Export compile commands for clangd
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(message_filters REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(pcl_ros REQUIRED)

find_package(yaml_cpp_vendor REQUIRED)
find_package(yaml-cpp REQUIRED)

add_library(tunnel_ceiling_filter SHARED src/tunnel_ceiling_filter.cpp)
target_include_directories(tunnel_ceiling_filter PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(tunnel_ceiling_filter yaml-cpp)

add_library(tunnel_ceiling_filter_ros SHARED src/tunnel_ceiling_filter_ros.cpp)
target_link_libraries(tunnel_ceiling_filter_ros tunnel_ceiling_filter)
ament_target_dependencies(tunnel_ceiling_filter_ros
  rclcpp std_msgs pcl_ros pcl_conversions tf2 tf2_ros tf2_geometry_msgs)

install(TARGETS tunnel_ceiling_filter tunnel_ceiling_filter_ros
  EXPORT export_terrain_ceiling_filter
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)
install(DIRECTORY include/ DESTINATION include)
ament_export_targets(export_terrain_ceiling_filter HAS_LIBRARY_TARGET)
ament_export_dependencies(
  yaml_cpp_vendor yaml-cpp rclcpp std_msgs pcl_ros pcl_conversions tf2 tf2_ros tf2_geometry_msgs)

add_executable(terrainAnalysis src/terrainAnalysis.cpp)
target_link_libraries(terrainAnalysis tunnel_ceiling_filter_ros)
ament_target_dependencies(
  terrainAnalysis
  rclcpp
  std_msgs
  sensor_msgs
  nav_msgs
  geometry_msgs
  tf2
  tf2_ros
  tf2_geometry_msgs
  message_filters
  pcl_ros
  pcl_conversions)

install(TARGETS terrainAnalysis DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_tunnel_ceiling_filter test/test_tunnel_ceiling_filter.cpp)
  target_link_libraries(test_tunnel_ceiling_filter tunnel_ceiling_filter)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
