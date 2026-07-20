# hikvision_ros2

ROS 2 Jazzy driver and interfaces for Hikrobot GigE cameras, including strict
IEEE 1588 PTP topology checks and Scheduled Action multi-camera acquisition.

## Packages

| Package | Purpose |
| --- | --- |
| `hik_camera` | Driver node, single/multi-camera examples, MCAP reference recorder and validator |
| `hik_camera_msg` | Frame metadata, synchronization/statistics messages, and driver services |

The repository intentionally contains no separate bringup or episode-recorder
package. Site composition lives in the parent workspace at
`src/apps/hik_camera_bringup`. The reference MCAP tools live in `hik_camera` so
the published data contract remains independently testable.

## Dependencies

- ROS 2 Jazzy
- OpenCV and `cv_bridge`
- Hikrobot MVS runtime through `libmvs 4.7.0.3`
- rosbag2 MCAP for reference episode recording

The validated Pixi channel for `libmvs` is
`https://prefix.dev/gabriel-robotics`. A parent workspace remains responsible
for selecting ROS and non-ROS dependency versions.

## Build

Place this repository in a ROS 2 workspace and run:

```bash
colcon build --packages-up-to hik_camera --symlink-install
source install/setup.bash
colcon test --packages-select hik_camera hik_camera_msg
```

## Launch

One launch file accepts any ROS parameter YAML:

```bash
# Defaults to hik_camera/config/multi_camera.yaml.
ros2 launch hik_camera hik_camera.launch.py

# Single-camera example.
ros2 launch hik_camera hik_camera.launch.py \
  config_file:=$(ros2 pkg prefix hik_camera)/share/hik_camera/config/single_camera.yaml

# Validate a site config without opening camera hardware.
ros2 launch hik_camera hik_camera.launch.py \
  config_file:=/absolute/path/to/site_camera.yaml validate_only:=true
```

See [`hik_camera/README.md`](hik_camera/README.md) for parameters, topics,
Scheduled Action requirements, recording, validation, and replay commands.

## Validation status

The staged integration history and real-hardware evidence are recorded in
[`docs/HIK_CAMERA_INTEGRATION_TASKS.md`](docs/HIK_CAMERA_INTEGRATION_TASKS.md).
Eight-camera acceptance on the 10 GbE Hik LAN covers `1080x720@30` and
`640x480@60` Scheduled Action (soak + MCAP record/validate). Eight-camera
`1080x720@60` was measured and is not accepted on the current switch path
(~30 fps per camera despite 10 GbE host NIC).
