cmake_minimum_required(VERSION 3.5)
project(pb_nav2_plugins)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

## By adding -Wall and -Werror, the compiler does not ignore warnings anymore,
## enforcing cleaner code.
add_definitions(-Wall -Werror)

## Export compile commands for clangd
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

find_package(ament_cmake_auto REQUIRED)
ament_auto_find_build_dependencies()

ament_auto_add_library(pb_back_up_frees_space_behavior SHARED
  src/behaviors/back_up_free_space.cpp
)

ament_auto_add_library(layers SHARED
  src/layers/intensity_voxel_layer.cpp
  src/layers/tunnel_gate_layer.cpp
)


add_library(pb_is_path_in_region_bt_node SHARED src/bt_nodes/is_path_in_region.cpp)
target_include_directories(pb_is_path_in_region_bt_node PRIVATE include)
ament_target_dependencies(pb_is_path_in_region_bt_node
  rclcpp nav_msgs nav2_util behaviortree_cpp_v3
)
install(TARGETS pb_is_path_in_region_bt_node LIBRARY DESTINATION lib)
target_compile_definitions(pb_is_path_in_region_bt_node PRIVATE BT_PLUGIN_EXPORT)

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_tunnel_navigation_tree test/test_tunnel_navigation_tree.py
    TIMEOUT 60 ENV ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=212)
  set(ament_cmake_clang_format_CONFIG_FILE "${CMAKE_SOURCE_DIR}/.clang-format")
  set(ament_cmake_clang_tidy_CONFIG_FILE "${CMAKE_SOURCE_DIR}/.clang-tidy")
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_path_in_region test/test_path_in_region.cpp
    SKIP_LINKING_MAIN_LIBRARIES ENV ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=213 TIMEOUT 30)
  target_include_directories(test_path_in_region PRIVATE include)
  ament_target_dependencies(test_path_in_region rclcpp nav_msgs behaviortree_cpp_v3)
  target_link_libraries(test_path_in_region pb_is_path_in_region_bt_node)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

pluginlib_export_plugin_description_file(nav2_core behavior_plugin.xml)
pluginlib_export_plugin_description_file(nav2_costmap_2d costmap_plugins.xml)

ament_auto_package(
  USE_SCOPED_HEADER_INSTALL_DIR
  INSTALL_TO_SHARE docs
)
