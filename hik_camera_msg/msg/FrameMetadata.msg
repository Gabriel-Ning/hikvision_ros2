std_msgs/Header header

string camera_name
string camera_serial

# Host-side sequence assigned when MV_CC_GetImageBuffer returns.
uint64 capture_sequence
uint64 frame_number
uint64 trigger_index

# Raw camera device timestamp. It is comparable across PTP-locked cameras,
# but is not ROS/Unix epoch time unless device_timestamp_ros_time_valid is true.
uint64 device_timestamp_ns
bool device_timestamp_ptp_locked
bool device_timestamp_ros_time_valid
builtin_interfaces/Time device_timestamp_ros

# CLOCK_MONOTONIC timestamp captured immediately after the SDK buffer arrives.
uint64 host_receive_monotonic_ns

uint8 VALUE_SOURCE_UNKNOWN=0
uint8 VALUE_SOURCE_FRAME_INFO=1
uint8 VALUE_SOURCE_DEVICE_READBACK=2

float32 exposure_time_us
bool exposure_time_valid
uint8 exposure_time_source
float32 gain_db
bool gain_valid
uint8 gain_source
uint32 lost_packet_count

uint32 width
uint32 height
string encoding
