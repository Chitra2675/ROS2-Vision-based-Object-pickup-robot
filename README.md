# object_pickup

A ROS 2 (`ament_python`) package for a vision-guided object-pickup robot. A camera-equipped differential-drive base detects a target object, drives toward it using PID steering, and grasps it with a servo gripper. Includes LiDAR-based obstacle avoidance and a live monitoring dashboard.

## Overview

The core control loop runs entirely inside `object_follower`:

```
/camera/image_raw ──► YOLO detection ──► PID steering ──► /cmd_vel
                                     └──► SEARCH → ALIGN → GRAB ──► /gripper_cmd
```

A separate `dashboard` node visualises the camera feed, a LiDAR radar plot, and detection info in a single Pygame window.

## Nodes

| Command | Node | Description |
|---------|------|-------------|
| `object_follower` | `object_follower` | Main controller: YOLO detection + PID steering + SEARCH/ALIGN/GRAB state machine. Publishes `/cmd_vel`, `/gripper_cmd`. |
| `yolo_detector` | `yolo_detector` | Standalone YOLO inference; publishes object center-x and area to `/object_info`. |
| `yellow_detector` | `yellow_detector` | Lightweight HSV colour detector (no ML); same `/object_info` output. |
| `dashboard` | `dashboard` | Pygame dashboard: camera + LiDAR radar + detection overlay. |

> `servo.py` (keyboard gripper teleop) and `lidarcheck.py` (LiDAR-only wander/avoid) are included but not yet registered as entry points. Add them to `setup.py` `console_scripts` to run them via `ros2 run`.

## Topics

| Topic | Type | Direction |
|-------|------|-----------|
| `/camera/image_raw` | `sensor_msgs/Image` | subscribed |
| `/scan` | `sensor_msgs/LaserScan` | subscribed |
| `/object_info` | `std_msgs/Float32MultiArray` | `[center_x, area]` |
| `/cmd_vel` | `geometry_msgs/Twist` | published |
| `/gripper_cmd` | `std_msgs/String` | `OPEN` / `CLOSE` / `HALF` |

## Requirements

- ROS 2 (tested with `rclpy`, package format 3)
- Python packages: `ultralytics`, `opencv-python`, `cv_bridge`, `numpy`, `pygame`
- A trained YOLO weights file (`best.pt`)

```bash
pip install ultralytics opencv-python numpy pygame
```

## Build

```bash
cd ~/ros2_ws
colcon build --packages-select object_pickup
source install/setup.bash
```

## Run

```bash
# Main pickup behaviour
ros2 run object_pickup object_follower

# Dashboard (separate terminal)
ros2 run object_pickup dashboard
```

## Notes

- The YOLO weights path is currently set inside the node source. Update it to point at your `best.pt`, or install the weights into the package share directory and load them with `ament_index_python.get_package_share_directory`.
- `time.sleep()` is used in the grab sequence for simplicity; for production use a timer-based state machine to avoid blocking the executor.

## License

TODO
