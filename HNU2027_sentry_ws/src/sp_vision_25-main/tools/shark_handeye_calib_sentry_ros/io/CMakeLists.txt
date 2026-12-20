# Only active Hikrobot backend: no MindVision, CAN, ROS or gimbal driver.
find_package(PkgConfig REQUIRED)
pkg_check_modules(LIBUSB REQUIRED IMPORTED_TARGET libusb-1.0)
if(CMAKE_SYSTEM_PROCESSOR MATCHES "x86_64|AMD64")
  set(HIK_ARCH amd64)
elseif(CMAKE_SYSTEM_PROCESSOR MATCHES "aarch64|arm64")
  set(HIK_ARCH arm64)
else()
  message(FATAL_ERROR "Unsupported Hikrobot architecture: ${CMAKE_SYSTEM_PROCESSOR}")
endif()
# A sourced ROS overlay can contain a different camera SDK. Prefer only the
# active system SDK, then the calibration tool's bundled copy.
set(HIKROBOT_SDK_ROOT "/opt/MVS" CACHE PATH "Active Hikrobot MVS SDK root")
find_library(HIKROBOT_LIBRARY NAMES MvCameraControl
  PATHS "${HIKROBOT_SDK_ROOT}/lib/64" "${HIKROBOT_SDK_ROOT}/lib/aarch64"
    "${HIKROBOT_SDK_ROOT}/lib/arm64" NO_DEFAULT_PATH)
if(NOT HIKROBOT_LIBRARY)
  find_library(HIKROBOT_LIBRARY NAMES MvCameraControl
    PATHS "${CMAKE_CURRENT_SOURCE_DIR}/hikrobot/lib/${HIK_ARCH}" NO_DEFAULT_PATH REQUIRED)
endif()
get_filename_component(HIKROBOT_LIBRARY_DIR "${HIKROBOT_LIBRARY}" DIRECTORY)
message(STATUS "Calibration Hikrobot SDK: ${HIKROBOT_LIBRARY}")
add_library(io STATIC camera.cpp hikrobot/hikrobot.cpp ../tools/logger.cpp)
target_include_directories(io PUBLIC ${PROJECT_SOURCE_DIR} ${OpenCV_INCLUDE_DIRS}
  ${CMAKE_CURRENT_SOURCE_DIR}/hikrobot/include)
target_link_libraries(io PUBLIC ${OpenCV_LIBS} yaml-cpp spdlog::spdlog fmt::fmt
  PkgConfig::LIBUSB "${HIKROBOT_LIBRARY}" Threads::Threads)
if(UNIX AND NOT APPLE)
  # DT_RPATH prevents LD_LIBRARY_PATH from substituting another camera SDK.
  # This applies only to executables linked to this calibration io target.
  target_link_options(io PUBLIC "-Wl,--disable-new-dtags" "-Wl,-rpath,${HIKROBOT_LIBRARY_DIR}")
endif()
