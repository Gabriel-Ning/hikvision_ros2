cmake_minimum_required(VERSION 3.8)

# libmvs + system GLIBC: use host g++ (pixi conda g++ links GLIBC_2.38+, host is 2.35).
find_program(HIK_HOST_GCC13 gcc-13)
find_program(HIK_HOST_GXX13 g++-13)
if(HIK_HOST_GCC13 AND HIK_HOST_GXX13)
  set(CMAKE_C_COMPILER "${HIK_HOST_GCC13}" CACHE FILEPATH "C compiler" FORCE)
  set(CMAKE_CXX_COMPILER "${HIK_HOST_GXX13}" CACHE FILEPATH "C++ compiler" FORCE)
  message(STATUS "hik_camera: host toolchain ${HIK_HOST_GXX13}")
else()
  find_program(HIK_HOST_GCC gcc)
  find_program(HIK_HOST_GXX g++)
  if(HIK_HOST_GCC AND HIK_HOST_GXX)
    set(CMAKE_C_COMPILER "${HIK_HOST_GCC}" CACHE FILEPATH "C compiler" FORCE)
    set(CMAKE_CXX_COMPILER "${HIK_HOST_GXX}" CACHE FILEPATH "C++ compiler" FORCE)
    message(STATUS "hik_camera: host toolchain ${HIK_HOST_GXX}")
  endif()
endif()

project(hik_camera)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(image_transport REQUIRED)
find_package(camera_info_manager REQUIRED)
find_package(diagnostic_updater REQUIRED)
find_package(diagnostic_msgs REQUIRED)
find_package(hik_camera_msg REQUIRED)
find_package(OpenCV 4 REQUIRED)

if(DEFINED ENV{CONDA_PREFIX})
  list(PREPEND CMAKE_PREFIX_PATH "$ENV{CONDA_PREFIX}")
endif()

find_package(libmvs QUIET)
if(libmvs_FOUND)
  message(STATUS "hik_camera: libmvs ${libmvs_VERSION} at ${MVS_ROOT}")
elseif(DEFINED ENV{MVS_ROOT})
  set(MVS_INCLUDE_DIR "$ENV{MVS_INCLUDE_DIR}" CACHE PATH "MVS include")
  set(MVS_LIB_DIR "$ENV{MVS_LIB_DIR}" CACHE PATH "MVS lib")
  message(STATUS "hik_camera: MVS from env ${MVS_ROOT}")
else()
  set(MVS_ROOT /opt/MVS CACHE PATH "Hikrobot MVS SDK root")
  set(MVS_INCLUDE_DIR ${MVS_ROOT}/include CACHE PATH "MVS include")
  set(MVS_LIB_DIR ${MVS_ROOT}/lib/64 CACHE PATH "MVS lib")
  message(STATUS "hik_camera: MVS system install at ${MVS_ROOT}")
endif()

set(_mvs_rpath "${MVS_LIB_DIR}")
if(DEFINED ENV{CONDA_PREFIX})
  list(APPEND _mvs_rpath "$ENV{CONDA_PREFIX}/lib")
endif()

add_library(ptp_action_core SHARED
  src/ptp_action_preview.cpp
)
target_include_directories(ptp_action_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
  ${MVS_INCLUDE_DIR}
  ${OpenCV_INCLUDE_DIRS}
)
target_link_directories(ptp_action_core PRIVATE
  ${MVS_LIB_DIR}
  $<$<BOOL:$ENV{CONDA_PREFIX}>:$ENV{CONDA_PREFIX}/lib>
)
target_link_libraries(ptp_action_core PUBLIC
  MvCameraControl
  pthread
  ${OpenCV_LIBS}
)
set_target_properties(ptp_action_core PROPERTIES
  BUILD_RPATH "${_mvs_rpath}"
  INSTALL_RPATH "${_mvs_rpath}"
)

add_executable(hik_camera_node
  src/hik_camera_node.cpp
  src/ros_bridge.cpp
)
target_include_directories(hik_camera_node PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  ${MVS_INCLUDE_DIR}
)
target_link_libraries(hik_camera_node ptp_action_core)
ament_target_dependencies(hik_camera_node
  rclcpp
  sensor_msgs
  std_msgs
  cv_bridge
  image_transport
  camera_info_manager
  diagnostic_updater
  diagnostic_msgs
  hik_camera_msg
)

install(TARGETS ptp_action_core hik_camera_node
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)
install(DIRECTORY include/
  DESTINATION include
)
install(DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
