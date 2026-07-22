cmake_minimum_required(VERSION 3.16)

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

project(hik_camera VERSION 0.1.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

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
find_package(Threads REQUIRED)
find_package(libmvs REQUIRED CONFIG)

message(STATUS "hik_camera: libmvs ${libmvs_VERSION}")

add_library(ptp_action_core SHARED
  src/ptp_action_preview.cpp
)
target_include_directories(ptp_action_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
  ${OpenCV_INCLUDE_DIRS}
)
target_link_libraries(ptp_action_core PUBLIC
  libmvs::MvCameraControl
  Threads::Threads
  ${OpenCV_LIBS}
)

add_executable(hik_camera_node
  src/hik_camera_node.cpp
  src/ros_bridge.cpp
)
target_include_directories(hik_camera_node PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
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
install(PROGRAMS
  scripts/hik_camera_acceptance.py
  scripts/hik_episode_record.py
  scripts/hik_episode_validate.py
  DESTINATION lib/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(ament_cmake_pytest REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()

  ament_add_gtest(hik_camera_core_test
    test/hik_camera_core_test.cpp
  )
  target_link_libraries(hik_camera_core_test ptp_action_core)

  ament_add_pytest_test(hik_camera_acceptance_test
    test/test_hik_camera_acceptance.py
  )

  add_executable(hik_camera_topic_probe
    test/hik_camera_topic_probe.cpp
  )
  ament_target_dependencies(hik_camera_topic_probe
    rclcpp
    sensor_msgs
  )
endif()

ament_package()
