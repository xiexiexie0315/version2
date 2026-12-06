cmake_minimum_required(VERSION 3.5)
project(rmoss_gz_base)

# Default to C++14
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 14)
endif()
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()
# ros package
find_package(ament_cmake REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(example_interfaces REQUIRED)
find_package(rmoss_interfaces REQUIRED)
find_package(tf2_ros REQUIRED)

# ignition package
# Fortress
find_package(ignition-transport11 REQUIRED)
set(IGN_TRANSPORT_VER ${ignition-transport11_VERSION_MAJOR})

find_package(ignition-msgs8 REQUIRED)
set(IGN_MSGS_VER ${ignition-msgs8_VERSION_MAJOR})

message(STATUS "Compiling against Ignition Fortress")


# include
include_directories(include)

# generate rmoss_gz_base lib
add_library(${PROJECT_NAME} SHARED
  src/gz_module/gz_chassis_actuator.cpp
  src/gz_module/gz_gimbal_actuator.cpp
  src/gz_module/gz_shoot_actuator.cpp
  src/gz_module/gz_gimbal_imu.cpp
  src/gz_module/gz_gimbal_encoder.cpp
  src/gz_module/gz_fold_encoder.cpp
  src/gz_module/gz_fold_actuator.cpp
  src/gz_module/gz_odometry.cpp
  src/gz_module/gz_light_bar_cmd.cpp
  src/pid.cpp
  src/chassis_controller.cpp
  src/gimbal_controller.cpp
  src/shooter_controller.cpp
  src/odometry_publisher.cpp
  src/rmua19_robot_base_node.cpp
)

set(dependencies
  rclcpp
  rclcpp_components
  std_msgs
  geometry_msgs
  sensor_msgs
  nav_msgs
  example_interfaces
  rmoss_interfaces
  tf2_ros
)

ament_target_dependencies(${PROJECT_NAME} ${dependencies})

target_link_libraries(${PROJECT_NAME}
    ignition-msgs${IGN_MSGS_VER}::core
    ignition-transport${IGN_TRANSPORT_VER}::core
)

# nodes
add_executable(rmua19_robot_base src/rmua19_robot_base_main.cpp)
target_link_libraries(rmua19_robot_base ${PROJECT_NAME})

# register component nodes
rclcpp_components_register_nodes(${PROJECT_NAME} "rmoss_gz_base::Rmua19RobotBaseNode")

# Install include directories
install(DIRECTORY include/
  DESTINATION include
)

# Install libraries
install(TARGETS ${PROJECT_NAME}
    EXPORT ${PROJECT_NAME}
    LIBRARY DESTINATION lib
    ARCHIVE DESTINATION lib
    RUNTIME DESTINATION bin
    INCLUDES DESTINATION include
)

# Install executables
install(TARGETS
      rmua19_robot_base
  DESTINATION lib/${PROJECT_NAME}
)

# Install executable scripts
install(PROGRAMS
        scripts/test_chassis_cmd.py
        scripts/test_gimbal_cmd.py
        scripts/test_gimbal_cmd2.py
        scripts/test_shoot_cmd.py
    DESTINATION lib/${PROJECT_NAME})

# test
if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # Load GoogleTest definitions in cppcheck for the fixture-based tests.
  list(APPEND AMENT_LINT_AUTO_EXCLUDE ament_cmake_cppcheck)
  ament_lint_auto_find_test_dependencies()
  find_package(ament_cmake_cppcheck REQUIRED)
  ament_cppcheck(LIBRARIES googletest)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_chassis_parameterization test/test_chassis_parameterization.cpp
    SKIP_LINKING_MAIN_LIBRARIES
    ENV ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=219 IGN_PARTITION=pb_chassis_parameterization_test
    TIMEOUT 90
  )
  ament_target_dependencies(test_chassis_parameterization ${dependencies})
  target_link_libraries(test_chassis_parameterization ${PROJECT_NAME})

  ament_add_gtest(test_controller_coordination test/test_controller_coordination.cpp
    SKIP_LINKING_MAIN_LIBRARIES
    ENV ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=228
    TIMEOUT 45
  )
  ament_target_dependencies(test_controller_coordination ${dependencies})
  target_link_libraries(test_controller_coordination ${PROJECT_NAME})

  ament_add_gtest(test_posture_control test/test_posture_control.cpp
    SKIP_LINKING_MAIN_LIBRARIES
    ENV ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=227
    TIMEOUT 45
  )
  ament_target_dependencies(test_posture_control ${dependencies})
  target_link_libraries(test_posture_control ${PROJECT_NAME})

  ament_add_gtest(test_pid_parameters test/test_pid_parameters.cpp
    SKIP_LINKING_MAIN_LIBRARIES
    ENV ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=231
    TIMEOUT 30
  )
  ament_target_dependencies(test_pid_parameters ${dependencies})
  target_link_libraries(test_pid_parameters ${PROJECT_NAME})
  ament_add_gtest(test_gimbal_control test/test_gimbal_control.cpp
    SKIP_LINKING_MAIN_LIBRARIES
    ENV ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=232 IGN_PARTITION=pb_gimbal_control_test
    TIMEOUT 90
  )
  ament_target_dependencies(test_gimbal_control ${dependencies})
  target_link_libraries(test_gimbal_control ${PROJECT_NAME})
  ament_add_gtest(test_fold_control test/test_fold_control.cpp
    SKIP_LINKING_MAIN_LIBRARIES
    ENV ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=226 IGN_PARTITION=pb_fold_control_test
    TIMEOUT 90
  )
  ament_target_dependencies(test_fold_control ${dependencies})
  target_link_libraries(test_fold_control ${PROJECT_NAME})
endif()

ament_export_targets(${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(${dependencies})
ament_export_dependencies(ignition-msgs${IGN_MSGS_VER})
ament_export_dependencies(ignition-transport${IGN_TRANSPORT_VER})
ament_package()
