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
| `/cameras/{name}/image_raw` | `sensor_msgs/Image` (`bayer_rggb8`, configured capture resolution) |
| `/cameras/{name}/camera_info` | `sensor_msgs/CameraInfo` |
| `/cameras/{name}/metadata` | `hik_camera_msg/FrameMetadata` |
| `/statistics` | `hik_camera_msg/CameraStatistics` |
| `/burst` | `hik_camera_msg/BurstStatistics` |

With `stable_identity_enable: true`, configure aligned identity arrays:

```yaml
camera_names: ["overhead_left"]
camera_serials: ["DA0000000"]
camera_frame_ids: ["overhead_left_camera_optical_frame"]
camera_calibration_urls: [""]
```

The stable topics are then:

```text
/cameras/overhead_left/image_raw
/cameras/overhead_left/camera_info
/cameras/overhead_left/metadata
```

Configuration order controls acquisition order; SDK discovery order and IP
addresses do not define identity. Missing/duplicate serials, names, frame IDs,
or mismatched array lengths reject startup. Mount transforms are intentionally
not fabricated here: publish calibrated `base_link -> *_camera_optical_frame`
transforms from the robot URDF or a calibrated static-transform owner.

## Services

- `~/start_recording`, `~/stop_recording`
- `~/stop_capture`
- `~/reset_statistics`

## Build

Requires Hikrobot MVS SDK (`libmvs` via pixi, or `MVS_ROOT=/opt/MVS`).

Uses **host g++-13** for system GLIBC compatibility (same as `HK_SDK` / `PtpActionPreview`).

The Pixi environment loads `.config/cyclonedds_default.xml`, which raises DDS
UDP socket buffers to 10 MiB for large image samples. For cross-machine use,
copy `.config/cyclonedds_template.xml`, set the dedicated LAN interface and
peer, and override `CYCLONEDDS_URI` with that site's absolute file URL.

```bash
colcon build --packages-up-to hik_camera --symlink-install
source install/setup.bash
```

## Run

```bash
ros2 launch hik_camera hik_camera.launch.py
```

The launch file has one argument, `config_file`, and defaults to
`config/multi_camera.yaml`. The package intentionally ships only two parameter
examples:

- `single_camera.yaml`: one serial-selected camera without PTP.
- `multi_camera.yaml`: seven-camera strict PTP Scheduled Action at
  1080×720@30, matching the validated 2.5 GbE setup.

Use the same launch entrypoint for either case:

```bash
# Multi-camera default.
ros2 launch hik_camera hik_camera.launch.py

# Single camera.
ros2 launch hik_camera hik_camera.launch.py \
  config_file:=$(ros2 pkg prefix hik_camera)/share/hik_camera/config/single_camera.yaml

# Validate a selected file without opening MVS hardware.
ros2 launch hik_camera hik_camera.launch.py \
  config_file:=/absolute/path/to/site_camera.yaml validate_only:=true
```

Multi-camera profiles default to Scheduled Action Command. The validated lead
is 20 ms at 30 Hz and 5 ms at 60 Hz; it is a command-delivery margin and must
fit inside one frame period. Immediate Action is retained only as an explicit
diagnostic fallback by setting `action_time_enable:=0`.

The validated seven-camera profile uses Scheduled Action Command and 25 us
GigE packet pacing at 1080×720@30. Host steady time is mapped to the master
camera's PTP clock before streaming and refreshed every 10 seconds outside the
30 Hz trigger thread. The trigger path performs no per-frame GVCP reads.

```bash
ros2 launch hik_camera hik_camera.launch.py \
  config_file:=/absolute/path/to/multi_camera.yaml
```

`inter_packet_delay_us` is converted to `GevSCPD` using each camera's reported
`GevTimestampTickFrequency`. `frame_transmission_delay_step_us` optionally maps
camera index to `GevSCFTD`; it is zero in the validated profile.
`action_clock_refresh_sec` bounds host/PTP oscillator drift without blocking
Action Command transmission.

For the validated 2.5 GbE, seven-camera 60 Hz profile, copy
`multi_camera.yaml` to the site configuration and change only:

```yaml
width: 640
height: 480
frame_rate: 60.0
action_lead_ms: 5
stats_interval_sec: 60
```

The lead is a delivery deadline margin, not the PTP sync error, and must be
shorter than the 16.667 ms frame period. To change camera count, update
`max_cameras` and all four identity arrays together. The future eight-camera
1080×720@60 target requires the deferred 10 GbE validation.

For the validated single-camera, non-PTP path:

```bash
# Edit the serial and calibration URL first.
ros2 launch hik_camera hik_camera.launch.py \
  config_file:=$(ros2 pkg prefix hik_camera)/share/hik_camera/config/single_camera.yaml
```

An empty `camera_calibration_url` publishes explicitly uncalibrated
`CameraInfo` (`K[0] == 0.0`). Use a `file://` or `package://` calibration URL;
the driver never fabricates focal lengths.

## Reference episode recording and replay

The reference episode format is rosbag2 MCAP. It preserves the published
Bayer images and their ROS headers instead of converting them to a fixed-rate
video. Every camera contributes three required topics:

- `/cameras/<stable_name>/image_raw` (`sensor_msgs/msg/Image`)
- `/cameras/<stable_name>/camera_info` (`sensor_msgs/msg/CameraInfo`)
- `/cameras/<stable_name>/metadata` (`hik_camera_msg/msg/FrameMetadata`)

The recorder also includes `statistics` and `burst` when available. Before it
starts, it requires exactly the requested number of complete camera topic
groups. The episode directory contains the MCAP bag, source camera YAML,
runtime parameter dump, topic/type manifest, Git revision, and exact recorder
command. After rosbag2 closes, SHA-256 checksums cover every MCAP/metadata file,
the source config, runtime parameters, and manifest; validation rejects missing
or modified files.

```bash
# Start hik_camera separately, wait for strict PTP convergence, then record.
ros2 run hik_camera hik_episode_record.py \
  --output /data/hik_episode_001 \
  --config /absolute/path/to/multi_camera.yaml \
  --camera-count 7 --duration 30

# Offline deterministic contract validation. Nonzero exit means rejection.
ros2 run hik_camera hik_episode_validate.py \
  /data/hik_episode_001 --min-frames 850 --expected-rate 30

# Replay publishes the original message types, topic names and header stamps.
ros2 bag play /data/hik_episode_001/bag --clock
```

For 30 seconds of seven-camera 1080x720 Bayer at 30 Hz, allow at least 6 GB of
free space including margin. Record to a local NVMe device. The default 1 GiB
rosbag cache absorbs short storage stalls; `fastwrite` avoids compression CPU
contention during acquisition. Archive/checksum policy may be applied after
the bag is closed.

The validator checks topic types; image/CameraInfo/metadata counts and matching
headers; Bayer encoding and dimensions; stable name/serial; monotonic ROS,
capture-sequence and device timestamps; complete cross-camera trigger-index
membership; and maximum device-timestamp spread. It writes
`validation_report.json` into the episode directory.

Recorder startup/shutdown may cut through an Action burst because rosbag2
subscriptions close independently. Validation therefore uses the intersection
of every camera's trigger-index range and requires every burst inside that
closed common interval to be complete. Only the open boundary bursts are
trimmed; an incomplete interior burst still fails the episode.
The validator also requires every integer trigger index in the common interval
and can enforce the effective rate derived from message header timestamps with
`--expected-rate` (default tolerance: 2%). This catches a trigger skipped by
all cameras, which a membership-only comparison would otherwise miss.

The driver's `start_recording`/`stop_recording` MP4 service remains a preview
facility. MP4 is not the reproducible episode format because it loses Bayer
samples, original timestamps, trigger identity, and frame metadata.
