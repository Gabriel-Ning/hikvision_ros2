cmake_minimum_required(VERSION 3.16)
project(hik_camera_msg VERSION 0.1.0)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)
find_package(builtin_interfaces REQUIRED)

set(msg_files
  "msg/CameraStatus.msg"
  "msg/LatencyStatistics.msg"
  "msg/SynchronizationStatistics.msg"
  "msg/BurstStatistics.msg"
  "msg/CameraStatistics.msg"
  "msg/TriggerEvent.msg"
  "msg/FrameMetadata.msg"
)

set(srv_files
  "srv/StartRecording.srv"
  "srv/StopRecording.srv"
  "srv/StopCapture.srv"
  "srv/ResetStatistics.srv"
)

rosidl_generate_interfaces(${PROJECT_NAME}
  ${msg_files}
  ${srv_files}
  DEPENDENCIES std_msgs builtin_interfaces
)

ament_export_dependencies(rosidl_default_runtime)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
