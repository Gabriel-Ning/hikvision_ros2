# Hik Camera Integration Tasks

This document tracks the staged integration of the Hikrobot ROS 2 camera
driver. Complete and record each gate before starting the next one.

## Current baseline

Validated on 2026-07-17:

- `hik_camera_msg` and `hik_camera` build in the locked ROS 2 Jazzy Pixi
  environment with `libmvs 4.7.0.3` and pass their local unit/lint gates.
- Seven real MV-CS016-10GC cameras pass strict `1 Master + 6 Slave` PTP,
  Scheduled Action, stable identity, Bayer image/CameraInfo/FrameMetadata
  publication, and zero-loss acquisition at the approved 2.5 GbE profiles.
- The reference MCAP recorder and offline validator pass fixed-duration record,
  checksum, deterministic data-contract, and live replay gates for both
  `1080x720@30` and `640x480@60`.

Deferred hardware validation:

- The eighth-camera `1080x720@60` target requires the planned 10 GbE host NIC
  and an eighth connected camera. It is not part of the completed 2.5 GbE
  baseline and must be run before claiming the 10 GbE production target.

Hardware constraint for the staged run:

- The current host has a 2.5 GbE camera uplink. Scale the real-camera gates only
  as far as `1080x720@30` remains stable on that link.
- The full eight-camera/10 GbE production gate is deferred until a 10 GbE NIC
  is available after the other tasks are complete.

## Task 1 — Fix the `libmvs` package ABI boundary

**Objective:** Make `libmvs`, FFmpeg, OpenCV, and the ROS camera executable
coexist in one locked Pixi environment.

**Scope:** `Gabriel-Ning/libmvs` packaging only. Do not modify camera behavior.

**Known cause:** The current `libmvs` package owns
`$PREFIX/lib/libavutil.so.60` and points it at MVS's older
`ThirdParty/libavutil.so.60.8.100`. This clobbers FFmpeg 8.1.2's
`libavutil.so.60.26.102`.

**Implementation candidate:**

- Remove generic FFmpeg and USB compatibility libraries from the top-level
  prefix of the camera-control package.
- Package only the runtime closure needed by `libMvCameraControl.so` and GigE
  acquisition.
- If MVS media/GUI libraries require vendor FFmpeg, split them into an optional
  package. Do not load that package into the ROS driver process.
- Add package tests that reject ownership of top-level `libavutil.so.*` and
  `libswscale.so.*`.

**Offline gate:**

```bash
readelf -d "$CONDA_PREFIX/lib/libMvCameraControl.so" | grep NEEDED
readlink -f "$CONDA_PREFIX/lib/libavutil.so.60"
python -c "import cv2; print(cv2.__version__)"
```

**Expected:**

- `libMvCameraControl.so` resolves all required libraries.
- `libavutil.so.60` resolves to the FFmpeg package, not MVS `ThirdParty`.
- OpenCV imports without a symbol lookup error.

**ROS smoke gate (safe: enumeration only, no acquisition):**

```bash
ros2 run hik_camera hik_camera_node --ros-args \
  -p max_cameras:=0 -p ptp_wait_sec:=0 -p run_duration_sec:=1
```

**Pass:** The process reaches MVS initialization/device enumeration and does
not fail in the dynamic loader. A non-zero exit caused by zero selected cameras
is acceptable for this gate.

**Fail:** Any `symbol lookup error`, clobbered shared-library link, or OpenCV
import failure. Stop here and do not change the driver to mask the package bug.

## Task 2 — Import the core packages and establish a CI baseline

**Objective:** Place only the driver and interface packages under sensors and
make their offline checks reproducible.

**Target layout:**

```text
src/embodiments/sensors/hik_camera/
src/embodiments/sensors/hik_camera_msg/
```

`hik_camera_bringup` and the earlier standalone `episode_recorder` are outside
the released driver repository. Higher-level workspaces own bringup; the small
reference MCAP recorder/validator stays inside `hik_camera` to verify its data
contract without adding a third package.

**Changes:**

- Move the two packages without changing runtime behavior.
- Remove nested-repository artifacts and generated Python cache files.
- Fix compiler warnings and lint failures.
- Add a Pixi build/test task or document the existing workspace commands.
- Add parameter/config parsing tests that require no camera.

**Gate:**

```bash
pixi run build
pixi run test
```

**Pass:** Both packages build in the main workspace; their tests have zero
failures; no new warnings originate from these packages.

## Task 3 — Validate the single-camera path and calibration contract

**Objective:** Provide a safe single-camera configuration independent of PTP.

**Changes:**

- Add `single_camera.yaml` and a launch entrypoint.
- Select the camera by serial number.
- Validate resolution, frame rate, exposure, gain, packet size, and serial.
- Use `camera_info_manager` with a per-camera calibration URL.
- Publish an explicitly uncalibrated `CameraInfo` when no calibration exists;
  never publish fabricated focal lengths.

**Offline gate:** Launch/config tests confirm parameter propagation and reject
invalid values without opening hardware.

**Real-sensor gate (one camera, no robot motion):** Verify stable image topic,
declared encoding, frame rate, frame ID, diagnostics, and CameraInfo status.

**Pass:** One selected serial publishes the expected image at the configured
rate with no sustained packet loss. CameraInfo is either calibrated and valid
or explicitly uncalibrated.

## Task 4 — Stabilize camera identity, topics, and TF names

**Objective:** Make physical camera identity independent of SDK enumeration
order.

**Configuration contract:**

```yaml
cameras:
  - name: overhead_left
    serial: "REPLACE_WITH_SERIAL"
    frame_id: overhead_left_camera_optical_frame
    calibration_url: "REPLACE_WITH_URL"
```

Names describe position in the robot coordinate convention. Serial numbers
bind those names to hardware. IP addresses remain diagnostic data only.

**Expected topics:**

```text
/cameras/overhead_left/image_raw
/cameras/overhead_left/camera_info
/cameras/overhead_left/metadata
```

**Gate:** Reverse the configured serial order and restart discovery.

**Pass:** Topics and frame IDs still refer to the same physical cameras; a
missing or duplicate serial prevents high-precision startup.

## Task 5 — Publish per-frame timing and acquisition metadata

**Objective:** Preserve camera acquisition semantics through ROS publication
and recording.

**Per-frame data:**

- device/PTP timestamp
- host receive timestamp
- frame number and trigger index
- actual `fExposureTime` and gain
- lost-packet count
- camera serial/name

**Changes:** Carry the frame and its metadata atomically from the grab thread.
Do not stamp all cameras with the ROS main-loop publication time. Define and
document how the device timestamp maps to ROS time; do not call it exposure
start/end until verified for the camera model.

**Offline gate:** Unit tests cover timestamp conversion, rollover, metadata-to-
image association, and stale/duplicate frame rejection.

**Real-sensor gate:** Vary exposure deliberately and confirm each published
frame reports the matching `fExposureTime`. Compare device timestamp spread
within each trigger burst.

**Pass:** Metadata remains paired with the correct image and trigger index;
published acquisition timestamps are monotonic and preserve measured camera
skew.

## Task 6 — Add the high-precision PTP scheduled-action mode

**Objective:** Provide a strict, observable configuration for synchronized
multi-camera capture.

**Mode:** One camera becomes PTP master, the others slaves. The host broadcasts
the Action Command to all cameras; the master supplies the common clock and
does not relay the trigger.

**Changes:**

- Add a PTP acquisition state machine: discover, open, configure, wait for
  lock, verify topology, arm, capture, monitor.
- Require the configured camera count and serial set.
- Support scheduled Action Command with a future PTP action time when all
  selected models/firmware support it.
- Define explicit fallback policy for unsupported scheduled action.
- Stop triggering or fail safely on PTP loss according to configuration.

**Gate:** First use two cameras at a conservative rate. Verify `1 master + 1
slave`, scheduled trigger acknowledgements, monotonic trigger indices, and
timestamp spread before scaling camera count.

**Pass:** Startup is rejected when topology or serial membership is wrong;
capture stops or reports the configured degraded state after forced PTP loss.

## Task 7 — Scale real-hardware validation from one to eight cameras

**Objective:** Increase hardware scope one observable step at a time.

**Gates:**

1. One camera, free run, `1080x720@30`.
2. Two cameras, immediate Action Command.
3. Two cameras, PTP scheduled Action Command.
4. Four cameras, scheduled Action Command.
5. Eight cameras, scheduled Action Command.

For every gate record camera count, PTP topology, effective FPS, burst success
rate, timestamp-spread percentiles, packet loss, CPU usage, and NIC throughput.

**Pass:** Each gate meets its configured camera count and rate without
sustained loss and stays within the agreed timestamp-spread threshold. Do not
advance by hiding a missing camera or reducing the expected count.

## Task 8 — Validate bandwidth, degradation, recording, and replay

**Objective:** Establish a production profile and a deterministic fallback.

At `1080x720@30`, eight BayerRG8 streams carry about `1.49 Gbit/s` of image
payload before protocol overhead. Converting all streams to BGR8 creates about
`560 MB/s` of image data before DDS copies and recording overhead.

**Preferred policy:**

- Keep the camera transport and primary ROS stream in BayerRG8.
- Convert to BGR only for consumers that require it.
- Use a 10 GbE aggregate uplink for the eight-camera target.
- Use Scheduled Action by default: 20 ms lead at 30 Hz and 5 ms at 60 Hz.
- On the current 2.5 GbE host, use one of the measured seven-camera profiles:
  `1080x720@30` or the explicit `640x480@60` fallback.
- Reserve `1080x720@60` for the pending eight-camera 10 GbE gate; do not
  silently reduce camera count or effective rate.

**Gate:** Record a fixed-duration episode for each approved profile, replay it,
and verify topic counts, message types, frame dimensions, timestamp monotonicity,
cross-camera burst membership, and dropped-frame counts.

**Pass:** The selected production and fallback profiles have recorded evidence
and can be replayed without changing camera identity or timestamp semantics.

## Resolved repository boundary

- The standalone repository publishes only `hik_camera` and `hik_camera_msg`.
- System bringup and visualization belong to a parent application workspace.
- Future generic episode recording may be developed elsewhere; the reference
  MCAP recorder/validator remains in `hik_camera` as executable acceptance
  tooling for the published topics and messages.

## Deferred hardware decisions

- Exact PTP spread threshold; determine from camera model capability and real
  measurements rather than selecting an arbitrary number.
- Exact device-timestamp epoch and exposure-event meaning for each deployed
  camera model/firmware.

## Progress log

| Task | Status | Evidence |
| --- | --- | --- |
| 1. `libmvs` ABI | Completed | Published and locked same-version build `4.7.0.3-hb0f4dca_2`; locked install resolves FFmpeg's `libavutil.so.60.26.102` and OpenCV 4.13 loads; seven MV-CS016-10GC cameras were discovered; two smoke runs opened one camera and returned three consecutive 1440x1080 software-triggered frames with increasing device timestamps and zero lost packets |
| 2. Core import/CI | Completed | Imported `hik_camera` and `hik_camera_msg` under `src/embodiments/sensors`; locked Pixi build completed both packages against `libmvs 4.7.0.3`; offline test result: 30 tests, 0 errors, 0 failures (6 skipped), including three core GTest cases plus CMake/XML/C++/Python lint checks |
| 3. Single camera/calibration | Completed | Added a serial-bound, non-PTP 1080x720@30 profile and `validate_only` launch gate; invalid 40 ms exposure was rejected before MVS initialization; DA9342615 completed 20 s with 600/600 bursts, 0 misses, 0 action failures, 0 grab failures, and 29.93 Hz effective acquisition; ROS published 1080x720 `bayer_rggb8` with `hik_camera_optical_frame`; empty calibration URL produced explicit uncalibrated CameraInfo (`K[0]=0`) |
| 4. Identity/topics/TF | Completed | Added aligned name/serial/frame/calibration identity arrays and strict duplicate/missing validation; configured serial order now overrides SDK enumeration order; two-camera real-sensor gate opened DA9342615/DA9342471 in both forward and reverse order while `/cameras/identity_a` remained DA9342615 and `/cameras/identity_b` remained DA9342471 with stable optical frame IDs; a nonexistent serial was rejected before any camera handle was opened |
| 5. Per-frame metadata | Completed | Added an atomic Bayer-frame/metadata snapshot and `FrameMetadata` topic; ROS image stamps now derive from the SDK-buffer receive time; offline conversion/rollover/stale tests pass; MV-CS016-10GC Chunk Timestamp/Gain/Exposure/Framecounter/ExtTriggerCount were enabled dynamically; real runs reported frame-native 10000 and 5000 us exposure (`source=FRAME_INFO`), increasing trigger indices, 1080x720 Bayer format, and zero lost packets at 30 Hz |
| 6. PTP scheduled action | Completed | Added strict serial-bound topology gating, continuous convergence polling, 1 Hz topology monitoring, stop-on-loss policy, and fail-vs-immediate scheduled-action fallback; the first real gate safely refused to arm at `1 Master + 0 Slave`; the repeat converged to DA9342471 Master + DA9342615 Slave and completed 30 s at 1080x720 with 288/288 complete two-camera bursts, two ACKs per action, zero misses/failures/grab failures, and device-timestamp spread p50 3.96 us, p95 10.48 us, max 12.65 us |
| 7. Hardware scale-up | Completed for current 2.5 GbE/seven-camera scope; 8-camera 10 GbE gate deferred | Seven-camera transport uses `GevSCPD` from a 25 us packet delay and Scheduled Action uses a low-rate host/PTP mapping refresh outside the trigger thread. A 120 s run held strict `1 Master + 6 Slave`, sent 3601/3601 scheduled actions at 29.99 Hz, measured 3599/3599 complete bursts at 29.98 Hz, and reported zero action failures, misses, grab failures, or lost packets. Device-timestamp spread was p50 10.39 us, p95 12.75 us, and max 13.43 us. The 640x480@60 Scheduled path passed a separate 30-minute acquisition soak. Only seven cameras are connected; the eighth-camera/10 GbE target remains an explicit future hardware gate. |
| 8. Bandwidth/record/replay | Completed for both approved 2.5 GbE profiles | The MCAP recorder captures Bayer Image, CameraInfo, FrameMetadata, statistics/burst, source/runtime config, topic types, Git revision, command, and SHA-256 checksums. The validator checks checksums, types, identity, dimensions/encoding, matched monotonic headers, capture/device sequences, continuous trigger indices, complete burst membership, device-time spread, and effective header rate. The 30 s `1080x720@30` gate passed 852/852 continuous complete bursts at 30.000 Hz with max spread 13.279 us; replay restored serial, Bayer encoding, and PTP topology. After removing the headless loop's fixed sleep, the 30 s `640x480@60` gate passed 1733/1733 continuous complete bursts at 59.999--60.000 Hz with max spread 13.450 us; replay restored serial `DA9342700`, 640x480 dimensions, and `bayer_rggb8`. The in-driver MP4 path remains preview-only. |

Task 7 60 Hz soak: seven 1080x720 Bayer streams require about 2.61 Gbit/s of
payload before GVSP/Ethernet overhead, so both Immediate and Scheduled short
gates saturated the 2.5 GbE host path and each camera delivered only about 30
Hz. The approved 2.5 GbE fallback is 640x480@60. After removing an invalid
periodic frame-association resync, the 30-minute Immediate gate completed
108000/108000 bursts at 60.00 Hz with zero grab failures or lost packets;
first/last-minute action-to-buffer means were 16.475/33.157 ms. The matching
Scheduled gate used a 5 ms lead and completed 108001/108001 bursts at 60.00 Hz
with zero failures or lost packets; first/last-minute means were 19.965/20.086
ms and the fitted trend was 0.0016 ms/min. Scheduled device timestamp spread
was p50 10.38 us, p95 12.75 us, and max 13.44 us. A 20 ms lead failed at 60 Hz
because it exceeds the 16.667 ms frame period and this camera family behaved
as if it had a single pending Scheduled Action slot; lead is a delivery margin,
not synchronization error.

Task 5 observation: without Chunk Mode, `MV_FRAME_OUT_INFO_EX::fExposureTime`,
gain, and trigger index were zero. The driver now enumerates supported Chunk
selectors and enables only timing/acquisition fields. Metadata distinguishes
frame-native values (`FRAME_INFO`) from the explicit device-node readback
fallback. Raw device timestamps remain non-ROS time until their epoch is
verified; `device_timestamp_ros_time_valid` therefore remains false.

Task 3 transport observation: acquisition and ROS publisher-call diagnostics
both measured about 30 Hz (`effective_fps=30.03`,
`ros_image_publish_rate_hz=29.66`), while a minimal C++ SensorDataQoS
subscriber initially received 8.74--13.80 Hz for 1080x720 `bayer_rggb8`. The
image publisher is BEST_EFFORT over `rmw_cyclonedds_cpp`; DDS sockets inherited
the host's 212,992-byte UDP receive buffer versus a 777,600-byte image sample,
and the kernel reported UDP receive-buffer errors. With CycloneDDS socket send
and receive buffers set to 10 MiB, the same C++ subscriber received 300 frames
in 9.964 seconds (30.008 Hz) while retaining automatic network-interface
selection. The resolved rate reduction was therefore DDS UDP socket buffering,
not camera acquisition, ROS bridge throughput, or the Task 3 image changes.

Task 7 root-cause A/B: with seven cameras at 1080x720@30, changing only
`action_time_enable` from scheduled (`1`) to immediate (`0`) restored the
Action loop from 8.13 Hz to 29.86 Hz. This identifies the per-frame synchronous
PTP timestamp latch/read as the source of the Action-rate collapse under load.
The repeated non-terminating A/B confirmed the distinction. Scheduled Action
fell to 6.94 Hz with only 2/107 complete bursts. Immediate Action held 29.99 Hz
for 15 seconds and reproduced the earlier system's growing transport delay:
bursts 1--300 were 100% complete at about 40 ms action-to-buffer latency, while
bursts 301--470 fell to 68--77% complete and complete frames arrived about
565--568 ms late. Device-timestamp spread remained about 48--61 us by window,
so trigger synchronization remained bounded while transport queued. The run
accumulated 786--913 lost packets per camera. A prior one-sample PTP status
query failure must not be called clock loss without persistent-status or clock-
offset evidence; congested GVCP can also make the status read return unknown.
In contrast, seven cameras at 640x480@30 completed 900/900 scheduled bursts
with zero lost packets. The high-resolution failure therefore contains a
separate GigE/host receive backlog and incast problem; aggregate 2.5 GbE average
capacity alone is not sufficient without packet/frame shaping and receive-path
validation.

Task 7 Scheduled Action fix: the failing implementation latched and read the
master PTP timestamp synchronously inside every 30 Hz trigger iteration. The
high-performance implementation takes a best-of-five clock mapping before
streaming, projects each host steady-clock deadline into PTP time with only
local integer arithmetic, and atomically refreshes that mapping every 10
seconds from the non-trigger main loop. In the 120 s seven-camera gate, all
clock refreshes occurred without reducing Action rate or losing a burst. The
first and last 10 s action-to-buffer means were 49.3077 and 49.2220 ms;
device-timestamp spread remained p50 10.39 us and p95 12.75 us.
