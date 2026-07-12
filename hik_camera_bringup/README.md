# hik_camera_bringup

Composite launch for **Hikrobot** multi-camera acquisition with optional tooling.

Driver and default config live in `hik_camera`.

## Launch

```bash
source install/setup.bash

# 8× camera + Foxglove Bridge (ws://127.0.0.1:8765)
ros2 launch hik_camera_bringup hik_8cam_foxglove.launch.py
```

For camera-only bringup, use `ros2 launch hik_camera hik_8cam.launch.py`.
