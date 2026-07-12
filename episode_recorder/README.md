# episode_recorder

**Video:** [https://www.youtube.com/watch?v=lXkloZll4PA](https://www.youtube.com/watch?v=lXkloZll4PA)



Minimalistic ROS 2 episode recorder for imitation learning. It records configurable topics into rosbag2 episodes (MCAP by default) and supports keyboard-driven start / stop / discard control.

## Quick start

Recommended full-stack launch:

```bash
ros2 launch so101_bringup recording_session.launch.py \
  experiment_name:=pick_and_place \
  task:="Pick up the cube and place it in the container." \
  use_rerun:=true
```

`use_rerun:=true` is recommended if you want to see the recording live during the session.

In a second terminal, run the keyboard controller:

```bash
ros2 run episode_recorder teleop_episode_keyboard
```

Episodes are saved under `~/.ros/so101_episodes/` by default.

## Package-only launch

Use this if the robot stack is already running and you only want the recorder:

```bash
ros2 launch episode_recorder recorder.launch.py \
  experiment_name:=pick_and_place \
  task:="Pick up the cube and place it in the container."
```



## 8× Hikrobot sync recording

Start cameras first (`ros2 launch hik_camera hik_8cam.launch.py`), wait ~40s for PTP
and stable publishing, then:

```bash
ros2 launch episode_recorder hik_8cam_record.launch.py
```

All settings live in `config/hik_8cam_record.yaml` (topics, `root_dir`, `experiment_name`,
`task`, storage). Episodes saved under `~/.ros/camera_episodes/8cam_sync/` by default.
Edit the YAML to change output path or experiment name.

Keyboard control: `ros2 run episode_recorder teleop_episode_keyboard`

## Keyboard controls

- `r` or `→` — start recording
- `s` or `←` — stop and save
- `d` or `Backspace` — discard current episode
- `t` — edit the recorder `task` parameter
- `h` — help
- `q` — quit

## 一键命令汇总

```bash
# 终端 1
ros2 launch hik_camera hik_8cam.launch.py
# 等 ~40 秒后，终端 2
ros2 launch episode_recorder hik_8cam_record.launch.py
# 终端 3
ros2 run episode_recorder teleop_episode_keyboard
# → 按 r 开始，按 s 保存
```



## Main files

- `launch/recorder.launch.py` — lifecycle recorder launch with auto-configure and auto-activate
- `config/default_config.yaml` — topics, storage backend, default experiment settings
- `src/episode_recorder.cpp` — recorder lifecycle node and bag writing logic
- `src/teleop_episode_keyboard.cpp` — interactive keyboard client for start / stop / discard



## Useful launch args

- `params_file` — YAML config file for topics and storage settings
- `root_dir` — optional override of YAML `root_dir`
- `experiment_name` — optional override of YAML `experiment_name`
- `task` — optional override of YAML `task`
- `recorder_ns` — optional recorder namespace

