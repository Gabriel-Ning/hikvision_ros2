cmake_minimum_required(VERSION 3.8)
project(hik_camera_msg)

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
ament_package()
