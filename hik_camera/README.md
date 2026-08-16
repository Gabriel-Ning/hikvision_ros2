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
Build with the workspace compiler. `libmvs` is an old vendor binary
(GLIBC ≤ 2.4) and does not need a host `g++-13` override.

The Pixi environment loads `.config/cyclonedds_default.xml` (see
`CYCLONEDDS_URI` in `pixi.toml`), which raises DDS UDP socket buffers to 10 MiB
for large image samples. For cross-machine use, edit that file in place to bind
the dedicated LAN interface and peers; do not add a second profile.

```bash
colcon build --packages-up-to hik_camera --symlink-install
source install/setup.bash
```

## Run

```bash
ros2 launch hik_camera hik_camera.launch.py
```

The launch file has one argument, `config_file`, and defaults to
`config/multi_camera.yaml`. Shipped files are **examples** (placeholder
serials). Site identities belong in `hik_camera_bringup`.

- `single_camera.yaml`: one serial-selected camera without PTP.
- `multi_camera.yaml`: eight-camera strict PTP Scheduled Action at
  1080×720@30 (validated timing).
- `multi_camera_60.yaml`: eight-camera strict PTP Scheduled Action at
  640×480@60 (validated timing). Eight-camera 1080×720@60 is not accepted
  on the current camera-switch path.

The driver publishes raw `sensor_msgs/Image` (`bayer_rggb8`) only. It does
not use `image_transport`: JPEG/Theora plugins would encode every camera on
the publisher thread and can break burst-atomic multi-camera sync.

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

The validated eight-camera profile uses Scheduled Action Command and 25 us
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
When Scheduled Action is enabled, `action_clock_refresh_sec` periodically
remeasures the host-monotonic/PTP-clock offset to bound oscillator drift. The
refresh runs outside both Action Command transmission and ROS publishing. It
has no effect on immediate Action mode.

For the eight-camera 60 Hz profile:

```bash
ros2 launch hik_camera hik_camera.launch.py \
  config_file:=$(ros2 pkg prefix hik_camera)/share/hik_camera/config/multi_camera_60.yaml
```

Lead is 5 ms at 60 Hz (must stay under the 16.667 ms frame period). To change
camera count, update `max_cameras` and all four identity arrays together.

For the validated single-camera, non-PTP path:

```bash
# Copy the example, replace REPLACE_WITH_SERIAL, then:
ros2 launch hik_camera hik_camera.launch.py \
  config_file:=/absolute/path/to/site_single_camera.yaml
```

An empty `camera_calibration_url` publishes explicitly uncalibrated
`CameraInfo` (`K[0] == 0.0`). Use a `file://` or `package://` calibration URL;
the driver never fabricates focal lengths.

## Production node acceptance

Validate the live eight-camera acquisition and ROS publishing path before
testing any recorder. Start the driver from site bringup (or a filled-in
copy of `multi_camera_60.yaml`), wait for the `1 Master + 7 Slave` PTP
topology, then run:

```bash
ros2 run hik_camera hik_camera_acceptance.py \
  --config $(ros2 pkg prefix hik_camera_bringup)/share/hik_camera_bringup/config/hik_8cam.yaml \
  --duration 30 \
  --max-spread-us 50 \
  --max-queue-high-watermark 8 \
  --report /tmp/hik_camera_acceptance.json
```

Acceptance requires all eight `Image`, `CameraInfo`, and `FrameMetadata`
streams to have matching headers and formats; full image payloads; consecutive
capture, frame, and trigger indices; a stable per-camera
`frame_number - trigger_index` offset; stable identities; zero lost packets;
PTP-locked timestamps; complete cross-camera bursts; at least 98% of the
configured rate; at most 50 us device-timestamp spread; correct PTP topology;
and zero Action, burst, queue-drop, late-frame, or duplicate-frame errors. The
script prints and writes a JSON report and returns nonzero on failure. It trims
only the open callback boundary at startup/shutdown; missing data inside the
closed common trigger interval remains a hard failure.

This is intentionally an end-to-end subscriber load test: at `640x480@60`,
the monitor consumes all eight raw streams (about 147 MB/s) in addition to the
driver's normal serialization work. Episode recording is tested only after
this gate passes.

Distributed acceptance on 2026-07-22 passed from a separate DDS subscriber
host for both production profiles. `1080x720@30` completed 1800/1800 bursts in
60 seconds with max spread 13.442 us. `640x480@60` completed 3600/3600 bursts
in 60 seconds with max spread 13.376 us. Both runs had exact configured rates,
strict `1 Master + 7 Slave`, queue high watermark 1, stable frame/trigger
offsets, and zero Action, burst, packet, queue, late-frame, duplicate-frame,
or UDP socket-buffer errors.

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
# Start hik_camera from site bringup, wait for strict PTP convergence, then record.
# 30 Hz production:
ros2 run hik_camera hik_episode_record.py \
  --output /data/hik_episode_30hz \
  --config $(ros2 pkg prefix hik_camera_bringup)/share/hik_camera_bringup/config/hik_8cam.yaml \
  --camera-count 8 --duration 30
ros2 run hik_camera hik_episode_validate.py \
  /data/hik_episode_30hz --min-frames 850 --expected-rate 30

# 60 Hz high-rate: copy multi_camera_60.yaml, fill serials, then:
ros2 run hik_camera hik_episode_record.py \
  --output /data/hik_episode_60hz \
  --config /absolute/path/to/site_8cam_60.yaml \
  --camera-count 8 --duration 30
ros2 run hik_camera hik_episode_validate.py \
  /data/hik_episode_60hz --min-frames 1700 --expected-rate 60

ros2 bag play /data/hik_episode_60hz/bag --clock
```

For 30 seconds of eight-camera recording, allow local NVMe headroom (about 7 GB
at 1080x720@30, less at 640x480@60). The default 1 GiB rosbag cache absorbs
short storage stalls; `fastwrite` avoids compression CPU contention during
acquisition.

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
