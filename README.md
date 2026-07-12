# hikvision_ros2

Hikrobot GigE multi-camera ROS 2 driver (PTP + Action Command).

## Packages

| Package              | Role                                              |
| -------------------- | ------------------------------------------------- |
| `hik_camera_msg`     | Messages and services                             |
| `hik_camera`         | Driver node + default launch/config               |
| `hik_camera_bringup` | Composite launch (e.g. Foxglove Bridge)             |

## Pixi 依赖（非 ROS）

在父 workspace 的 `pixi.toml` 中，`hik_camera` 相关**非 ROS** 依赖示例：

```toml
[workspace]
channels = ["robostack-jazzy", "conda-forge", "https://prefix.dev/gabriel-robotics"]

[dependencies]
libmvs = "4.7.0.3.*"
numpy = "*"
cmake = "*"
ninja = "*"
c-compiler = "*"
cxx-compiler = "*"
```

| 依赖 | 版本 | 说明 |
| ---- | ---- | ---- |
| `libmvs` | `4.7.0.3.*` | Hikrobot MVS SDK（GigE 相机控制） |
| `numpy` | `*` | `hik_camera_msg` Python 绑定构建 |
| `cmake` | `*` | 构建 |
| `ninja` | `*` | 构建 |
| `c-compiler` | `*` | 构建 |
| `cxx-compiler` | `*` | 构建 |

`libmvs` 来自 conda channel `https://prefix.dev/gabriel-robotics`。  
若不用 pixi，可改为本机安装 MVS SDK 并设置 `MVS_ROOT=/opt/MVS`。

父 workspace 中对应的 `[tasks]` 定义（供集成参考）：

```toml
[tasks]
build = "colcon build --packages-up-to hik_camera_bringup --symlink-install --cmake-args -Wno-dev"
hik-camera-build = "bash -lc 'rm -rf build/hik_camera install/hik_camera && colcon build --packages-up-to hik_camera_bringup --symlink-install --cmake-args -Wno-dev'"
```

等价的 colcon 命令：

```bash
# 构建 hik_camera_msg、hik_camera、hik_camera_bringup
colcon build --packages-up-to hik_camera_bringup --symlink-install

# 仅重建 hik_camera（清理后重编）
rm -rf build/hik_camera install/hik_camera
colcon build --packages-up-to hik_camera_bringup --symlink-install
```

## Build

```bash
colcon build --packages-up-to hik_camera_bringup --symlink-install
source install/setup.bash
```

Requires Hikrobot MVS SDK (`libmvs` via pixi, or `MVS_ROOT=/opt/MVS`)。  
`hik_camera` 构建时使用 **host g++-13** 以兼容系统 GLIBC（详见 `hik_camera/README.md`）。

## hik_camera 启动

Launch 与参数 YAML 在 `hik_camera` 包内。

### 配置巨型帧

```bash
sudo ip link set enp1s0 mtu 9000
```

### Launch 与配置文件

| Launch 文件 | 参数 YAML | 用途 |
| ----------- | --------- | ---- |
| `hik_camera/launch/hik_8cam.launch.py` | `hik_camera/config/hik_8cam.yaml` | 生产：8× @ 60 Hz，1920×1080，无头 |
| `hik_camera_bringup/launch/hik_8cam_foxglove.launch.py` | `hik_camera/config/hik_8cam.yaml` | 8 路相机 + Foxglove Bridge |

```bash
source install/setup.bash

# 生产（默认）
ros2 launch hik_camera hik_8cam.launch.py

# foxglove可视化（可选），打开 https://app.foxglove.dev，连接 ws://127.0.0.1:8765。
ros2 launch foxglove_bridge foxglove_bridge_launch.xml
```

或直接
```bash
ros2 launch hik_camera_bringup hik_8cam_foxglove.launch.py
```

### Topics

- `/cam_{0..7}/hik_camera/image_raw`
- `/cam_{i}/hik_camera/camera_info`
- `/statistics`, `/burst`

更多细节见 `hik_camera/README.md`、`hik_camera_bringup/README.md`。

## episode_recorder 录制

8 路 Hikrobot 同步采集时，先启动相机，待 PTP 稳定且 topic 持续发布（约 40 s）后再开始录制。

### Launch 与配置文件

| Launch 文件 | 参数 YAML | 说明 |
| ----------- | --------- | ---- |
| `launch/hik_8cam_record.launch.py` | `config/hik_8cam_record.yaml` | 8 路 Hikrobot 专用入口（推荐） |

`hik_8cam_record.launch.py` 内部 include `recorder.launch.py`，并固定传入 `hik_8cam_record.yaml`。

`hik_8cam_record.yaml` 主要配置：

- **topics**：8× `image_raw` + 8× `camera_info`（共 16 个 topic）
- **root_dir**：`~/.ros/camera_episodes`
- **experiment_name**： 设置实验名称，也就是 `root_dir\experiment_name`下文件路径
- **task**：设置任务名称，episode 元数据
- **start_gate_max_age_s**：开始录制前要求所有 topic 在窗口内均有数据

```bash
source install/setup.bash

# 终端 1：相机
ros2 launch hik_camera hik_8cam.launch.py

# 等 ~40 秒后，终端 2：录制
ros2 launch episode_recorder hik_8cam_record.launch.py

# 终端 3：键盘控制
ros2 run episode_recorder teleop_episode_keyboard
# → 按 r 开始，按 s 保存
```

键盘：`r` 开始 · `s` 保存 · `d` 丢弃 · `q` 退出。详见 `episode_recorder` 包 README。
