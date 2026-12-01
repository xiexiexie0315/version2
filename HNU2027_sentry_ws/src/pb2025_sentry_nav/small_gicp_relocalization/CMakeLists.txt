cmake_minimum_required(VERSION 3.11)
project(small_gicp_relocalization)

## Use C++14
set(CMAKE_CXX_STANDARD 14)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

## By adding -Wall and -Werror, the compiler does not ignore warnings anymore,
## enforcing cleaner code.
# add_definitions(-Wall -Werror)

## Export compile commands for clangd
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

#######################
## Find dependencies ##
#######################

find_package(ament_cmake_auto REQUIRED)
find_package(OpenMP REQUIRED)
ament_auto_find_build_dependencies()

# Add small_gicp dependency
# If GitHub is unreachable, put a local small_gicp source tree in:
#   ${CMAKE_CURRENT_SOURCE_DIR}/small_gicp
# or pass -DSMALL_GICP_SOURCE_DIR=/path/to/small_gicp to cmake.
set(SMALL_GICP_SOURCE_DIR "" CACHE PATH "Path to a local small_gicp source directory (offline build)")
if(SMALL_GICP_SOURCE_DIR)
  if(NOT EXISTS "${SMALL_GICP_SOURCE_DIR}/CMakeLists.txt")
    message(FATAL_ERROR "SMALL_GICP_SOURCE_DIR is set but not a valid small_gicp source tree: ${SMALL_GICP_SOURCE_DIR}")
  endif()
  set(FETCHCONTENT_SOURCE_DIR_SMALL_GICP "${SMALL_GICP_SOURCE_DIR}")
  message(STATUS "small_gicp: using local source directory ${SMALL_GICP_SOURCE_DIR}")
elseif(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/small_gicp/CMakeLists.txt")
  set(FETCHCONTENT_SOURCE_DIR_SMALL_GICP "${CMAKE_CURRENT_SOURCE_DIR}/small_gicp")
  message(STATUS "small_gicp: using local source directory ${CMAKE_CURRENT_SOURCE_DIR}/small_gicp")
else()
  message(STATUS "small_gicp: local source not found, FetchContent will download from GitHub")
endif()

include(FetchContent)
fetchcontent_declare(
  small_gicp
  GIT_REPOSITORY https://github.com/koide3/small_gicp.git
  GIT_TAG "master"
)
fetchcontent_makeavailable(small_gicp)

###########
## Build ##
###########

ament_auto_add_library(${PROJECT_NAME} SHARED
  DIRECTORY src
)

target_link_libraries(${PROJECT_NAME} OpenMP::OpenMP_CXX small_gicp)

rclcpp_components_register_node(${PROJECT_NAME}
  PLUGIN small_gicp_relocalization::SmallGicpRelocalizationNode
  EXECUTABLE ${PROJECT_NAME}_node
)

#############
## Testing ##
#############

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_prior_pcd_frame test/test_prior_pcd_frame.py
    TIMEOUT 90 ENV ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=210)
  set(ament_cmake_clang_format_CONFIG_FILE "${CMAKE_SOURCE_DIR}/.clang-format")
  set(ament_cmake_clang_tidy_CONFIG_FILE "${CMAKE_SOURCE_DIR}/.clang-tidy")
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

#############
## Install ##
#############

ament_auto_package(
  USE_SCOPED_HEADER_INSTALL_DIR
  INSTALL_TO_SHARE
  launch
)
