# hik_camera

ROS 2 driver node for the validated **PtpActionPreview** multi-camera acquisition
program (IEEE 1588 PTP + GigE Vision Action Command).

## Behavior

- Single node, centralized Action Command broadcaster
- `std::thread` Action issuer + `pthread` grab thread per camera + main poll/display loop
- Identical SDK calls, burst/latency statistics, and image processing order

## Topics

| Topic | Type |
|-------|------|
| `/cam_{i}/hik_camera/image_raw` | `sensor_msgs/Image` (BGR8, 640×360 after resize) |
| `/cam_{i}/hik_camera/camera_info` | `sensor_msgs/CameraInfo` |
| `/statistics` | `hik_camera_msg/CameraStatistics` |
| `/burst` | `hik_camera_msg/BurstStatistics` |

## Services

- `~/start_recording`, `~/stop_recording`
- `~/stop_capture`
- `~/reset_statistics`

## Build

Requires Hikrobot MVS SDK (`libmvs` via pixi, or `MVS_ROOT=/opt/MVS`).

Uses **host g++-13** for system GLIBC compatibility (same as `HK_SDK` / `PtpActionPreview`).

```bash
colcon build --packages-up-to hik_camera --symlink-install
source install/setup.bash
```

## Run

```bash
ros2 launch hik_camera hik_8cam.launch.py
```

Default config: `config/hik_8cam.yaml` (8× @ 60 Hz, 1920×1080, headless).

For Foxglove bringup see `hik_camera_bringup/README.md`.
