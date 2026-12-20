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
find_library(HIKROBOT_LIBRARY NAMES MvCameraControl
  PATHS /opt/MVS/lib/64 /opt/MVS/lib/aarch64
    ${CMAKE_CURRENT_SOURCE_DIR}/hikrobot/lib/${HIK_ARCH} REQUIRED)
add_library(io STATIC camera.cpp hikrobot/hikrobot.cpp ../tools/logger.cpp)
target_include_directories(io PUBLIC ${PROJECT_SOURCE_DIR} ${OpenCV_INCLUDE_DIRS}
  ${CMAKE_CURRENT_SOURCE_DIR}/hikrobot/include)
target_link_libraries(io PUBLIC ${OpenCV_LIBS} yaml-cpp spdlog::spdlog fmt::fmt
  PkgConfig::LIBUSB "${HIKROBOT_LIBRARY}" Threads::Threads)
