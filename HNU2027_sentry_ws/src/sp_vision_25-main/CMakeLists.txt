cmake_minimum_required(VERSION 3.16.3)
project(sp_vision LANGUAGES C CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# On x86_64 use the installed MVS SDK instead of the bundled
# libMvCameraControl.so. The bundled SDK is kept for aarch64 builds.
option(SP_USE_SYSTEM_MVS
  "Use the installed MVS SDK instead of the bundled libMvCameraControl.so on x86_64" ON)
set(SP_MVS_ROOT "/opt/MVS" CACHE PATH "MVS SDK installation root")
set(SP_SYSTEM_MVS OFF)
if(CMAKE_SYSTEM_PROCESSOR MATCHES "x86_64" AND SP_USE_SYSTEM_MVS)
  if(NOT EXISTS "${SP_MVS_ROOT}/include/MvCameraControl.h" OR
     NOT EXISTS "${SP_MVS_ROOT}/lib/64/libMvCameraControl.so")
    message(FATAL_ERROR
      "System MVS SDK not found under ${SP_MVS_ROOT}. "
      "Install MVS or pass -DSP_USE_SYSTEM_MVS=OFF to use the bundled SDK.")
  endif()
  set(SP_SYSTEM_MVS ON)
  set(SP_MVS_INCLUDE_DIR "${SP_MVS_ROOT}/include")
  set(SP_MVS_LIB_DIR "${SP_MVS_ROOT}/lib/64")
  message(STATUS "Using system MVS SDK: ${SP_MVS_LIB_DIR}/libMvCameraControl.so")
endif()

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()
find_package(OpenCV REQUIRED)
find_package(fmt REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(spdlog REQUIRED)
find_package(yaml-cpp REQUIRED)
find_package(nlohmann_json REQUIRED)
find_package(Threads REQUIRED)
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(pb_rm_interfaces REQUIRED)
list(APPEND CMAKE_PREFIX_PATH "/opt/intel/openvino_2024.6.0/runtime/cmake")
find_package(OpenVINO REQUIRED COMPONENTS Runtime)
include_directories(${PROJECT_SOURCE_DIR} ${OpenCV_INCLUDE_DIRS} ${EIGEN3_INCLUDE_DIR})
add_subdirectory(tools)
add_subdirectory(io)
add_subdirectory(tasks/auto_aim)

function(sp_executable name source)
  add_executable(${name} ${source})
  target_link_libraries(${name} PRIVATE auto_aim tools io ${OpenCV_LIBS}
    fmt::fmt spdlog::spdlog yaml-cpp nlohmann_json::nlohmann_json Threads::Threads)
  if(SP_SYSTEM_MVS)
    # DT_RPATH (old dtags) is searched before LD_LIBRARY_PATH, so a workspace
    # copy of the old MVS SDK cannot shadow /opt/MVS/lib/64 at runtime.
    target_link_options(${name} PRIVATE "-Wl,--disable-new-dtags")
    set_target_properties(${name} PROPERTIES
      BUILD_RPATH "${SP_MVS_LIB_DIR}"
      INSTALL_RPATH "${SP_MVS_LIB_DIR}")
  endif()
endfunction()

sp_executable(standard_mpc src/standard_mpc.cpp)
sp_executable(auto_aim_debug_mpc src/auto_aim_debug_mpc.cpp)
target_link_libraries(standard_mpc PRIVATE ros_gimbal)
target_link_libraries(auto_aim_debug_mpc PRIVATE ros_gimbal)
option(SP_BUILD_CALIBRATION "Build camera and hand-eye calibration tools" ON)
if(SP_BUILD_CALIBRATION)
  foreach(name capture calibrate_camera calibrate_handeye calibrate_robotworld_handeye split_video)
    sp_executable(${name} calibration/${name}.cpp)
  endforeach()
endif()
option(SP_BUILD_TESTS "Build retained diagnostic programs (not run automatically)" ON)
if(SP_BUILD_TESTS)
  foreach(name auto_aim_test camera_detect_test camera_test fire_test detector_video_test
      handeye_test gimbal_test planner_test planner_test_offline)
    sp_executable(${name} tests/${name}.cpp)
  endforeach()
  if(SP_ROS2_AVAILABLE)
    foreach(name publish_test subscribe_test topic_loop_test)
      sp_executable(${name} tests/${name}.cpp)
    endforeach()
  endif()
endif()

# Automated checks use synthetic targets and a local pseudo-terminal, never robot hardware.
if(SP_BUILD_TESTS)
  enable_testing()
  sp_executable(mpc_chain_check tests/mpc_chain_check.cpp)
  sp_executable(serial_chain_check tests/serial_chain_check.cpp)
  target_link_libraries(serial_chain_check PRIVATE util)
  add_test(NAME mpc_chain COMMAND mpc_chain_check configs/standard_mpc.yaml)
  add_test(NAME serial_chain COMMAND serial_chain_check configs/standard_mpc.yaml)
  set_tests_properties(mpc_chain serial_chain PROPERTIES WORKING_DIRECTORY "${PROJECT_SOURCE_DIR}" TIMEOUT 20)
endif()

if(SP_BUILD_TESTS)
  sp_executable(ros_gimbal_check tests/ros_gimbal_check.cpp)
  target_link_libraries(ros_gimbal_check PRIVATE ros_gimbal)
  add_test(NAME ros_gimbal COMMAND ros_gimbal_check configs/standard_mpc.yaml)
  set_tests_properties(ros_gimbal PROPERTIES WORKING_DIRECTORY "${PROJECT_SOURCE_DIR}"
    TIMEOUT 20 ENVIRONMENT "ROS_LOCALHOST_ONLY=1;ROS_DOMAIN_ID=218")
endif()

if(SP_BUILD_TESTS)
  find_package(Python3 REQUIRED COMPONENTS Interpreter)
  add_test(NAME ros_gimbal_bridge COMMAND ${Python3_EXECUTABLE} -m pytest
    ${PROJECT_SOURCE_DIR}/tests/test_ros_gimbal_bridge.py -q)
  set_tests_properties(ros_gimbal_bridge PROPERTIES WORKING_DIRECTORY "${PROJECT_SOURCE_DIR}"
    TIMEOUT 30 ENVIRONMENT "ROS_LOCALHOST_ONLY=1;ROS_DOMAIN_ID=219;SP_ROS_GIMBAL_CHECK=$<TARGET_FILE:ros_gimbal_check>")
endif()

# ROS package runtime layout: no source/build directory is needed by the launcher.
install(TARGETS standard_mpc auto_aim_debug_mpc
  DESTINATION lib/${PROJECT_NAME})
if(SP_SYSTEM_MVS)
  set(SP_EXECUTABLE_INSTALL_RPATH "${SP_MVS_LIB_DIR}")
else()
  set(SP_EXECUTABLE_INSTALL_RPATH "$ORIGIN/..")
endif()
set_target_properties(standard_mpc auto_aim_debug_mpc PROPERTIES
  INSTALL_RPATH "${SP_EXECUTABLE_INSTALL_RPATH}")
install(DIRECTORY launch configs DESTINATION share/${PROJECT_NAME})
install(FILES assets/yolov5.xml assets/yolov5.bin assets/tiny_resnet.onnx
  DESTINATION share/${PROJECT_NAME}/assets)
if(CMAKE_SYSTEM_PROCESSOR MATCHES "x86_64")
  set(SP_HIKROBOT_ARCH amd64)
elseif(CMAKE_SYSTEM_PROCESSOR MATCHES "aarch64")
  set(SP_HIKROBOT_ARCH arm64)
endif()
if(NOT SP_SYSTEM_MVS)
  install(FILES io/hikrobot/lib/${SP_HIKROBOT_ARCH}/libMvCameraControl.so
    DESTINATION lib)
endif()
install(FILES LICENSE readme.md DESTINATION share/${PROJECT_NAME})
ament_package()
