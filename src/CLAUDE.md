# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

`AGENTS.md` in this directory holds the project rules and is authoritative. Its **Mandatory Change Control** section matters most: do not create, delete, rename, or move packages/files, and do not change dependencies, build systems, interfaces, or architecture, without explicit user approval.

Most package READMEs are in Vietnamese and contain the detailed hardware and protocol contracts. Read them before you change a node's interface.

## Environment

- This is a ROS 2 Humble colcon workspace. The **workspace root is the parent directory** (`/home/ndtruong/ackermann`, which holds `build/`, `install/`, `log/`, and `maps/`), and the packages are here in `src/`. Run colcon from the root.
- The workspace runs inside Docker. The repo root is mounted at `/home/rosdev/ros2_ws` (see `../docker-compose.yml` and `../.devcontainer/`). Enter it with `docker exec -it <container> bash`.
- The target is a **physical robot** (Raspberry Pi 4 + ESP32-S3 + RPLIDAR A1). Gazebo is not used, so don't add simulation dependencies.
- Build on the Pi itself (aarch64). Never copy `build/` or `install/` between the x86 laptop and the Pi.
- `sllidar_ros2/` is the vendored Slamtec driver (it was previously a nested git repo, pinned to commit `34300099…`). Keep your changes there minimal.

## Commands

```bash
source /opt/ros/humble/setup.bash
cd /home/rosdev/ros2_ws            # workspace root inside the container
rosdep install --from-paths src --ignore-src -r -y
colcon build                        # or: --packages-up-to ackermann_bringup / --packages-select <pkg>
source install/setup.bash

colcon test --packages-select <pkg>
colcon test-result --verbose
# Single pytest file in a Python package:
colcon test --packages-select ackermann_odometry --pytest-args -k test_flake8
# C++ odometry integration test (ament_cmake_pytest, launches the compiled node):
colcon test --packages-select ackermann_odometry_cpp --ctest-args -R odometry_integration
```

Python packages (`ackermann_odometry`, `ackermann_navigation`) run ament flake8, pep257, and copyright tests. `ackermann_kinematics` and `ackermann_odometry_cpp` have pytest integration tests that start the compiled node.

Common launches. Run only one of `mapping` and `robot` at a time:

```bash
ros2 launch ackermann_description model.launch.py        # robot-only RViz; fixed frame base_footprint
ros2 launch ackermann_bringup mapping.launch.py          # SLAM mapping, teleop from the remote PC over /cmd_vel
ros2 launch ackermann_bringup robot.launch.py            # localization on a saved map + Nav2, no RViz
ros2 launch ackermann_data_logger record.launch.py [map_yaml:=...]
ros2 run ackermann_mcu_bridge mcu_bridge --ros-args -p port:=/dev/ttyAMA0 -p baud_rate:=460800
```

Save a map during mapping with `ros2 run saver save_map <name>` (package `saver`; calls `/slam_toolbox/serialize_map` and `save_map`, writes to `/home/rosdev/ros2_ws/maps/` on the Pi). `robot.launch.py` loads `/home/rosdev/ros2_ws/src/maps/my_map` by default (from `ackermann_navigation/config/slam.yaml`). Override it with `slam_map_file:=<path without extension>`.

The ESP32 firmware (`ackermann_mcu_bridge/firmware/`) is **not** part of colcon. The only source is the Arduino sketch folder `ackermann_esp32s3/`; build it with the Arduino IDE or with PlatformIO (`platformio.ini` sets `src_dir` to that folder, env `esp32-s3-n16r8`).

## Architecture: data flow on the robot

```
/cmd_vel (Twist, m/s & rad/s)  ← teleop on the remote PC, or Nav2 (Regulated Pure Pursuit controller + SmacPlannerHybrid)
   → ackermann_kinematics (C++, exe `ackermann_kinematics`)
       → /steering_controller/commands  [L,R front angles, rad]
       → /wheel_velocity_controller/commands [L,R rear wheel rad/s]
   → ackermann_mcu_bridge (C++, exe `mcu_bridge`) — collapses the two angles into one center steering angle,
       sends a 24-byte COBS+CRC16 drive packet every 50 ms over UART (/dev/ttyAMA0, 460800)
   → ESP32-S3 firmware (motors, single servo, watchdog)

ESP32 telemetry (74-byte COBS frame: encoder counts + ICM-20948 IMU)
   → mcu_bridge → /joint_states (rear wheels measured; front steering/wheel are *commanded/estimated*),
                  /imu/data, /imu/mag, /imu/temperature
   → ackermann_odometry_cpp (exe `ackermann_odometry`) → /odom + TF odom→base_footprint
        (rear-encoder speed; yaw rate blended with the newest gyro Z if within 20 ms)
sllidar_ros2 → /scan (frame `laser`) → slam_toolbox → /map + TF map→odom → Nav2 costmaps
```

How the launch files compose:
- `ackermann_bringup/mapping.launch.py` and `robot.launch.py` are flat: each lists every node it starts (model.launch.py for TF, bridge, LiDAR include, C++ odometry, kinematics, slam_toolbox after 6 s). Mapping uses `async_slam_toolbox_node` with `ackermann_odometry/config/slam.yaml`; robot uses `localization_slam_toolbox_node` with `ackermann_navigation/config/slam.yaml` plus `map_file_name` from the `slam_map_file` launch argument, and both include `nav2_bringup.launch.py` after 15 s (mapping: skip with `nav:=false`). slam_toolbox serves `/map`; don't add a separate `map_server`.
- `ackermann_kinematics` updates every 20 ms and ramps toward the latest `/cmd_vel`. `max_acceleration`/`max_deceleration` default to 0 (no limit, used by `robot.launch.py`, where Nav2 smooths); `mapping.launch.py` sets them, plus a slower `max_steering_rate`, so keyboard teleop accelerates and steers gradually.
- Robot dimensions live only in `ackermann_description/config/robot.yaml` (wheelbase, tracks, wheel radius, steering axis offset, max steering angle, max wheel speed). The URDF reads it with `xacro.load_yaml`, and the launches pass it to the bridge, kinematics, and odometry nodes. The node code defaults are only fallbacks for `ros2 run`.

Invariants to preserve:
- Exactly **one** publisher each of `odom→base_footprint`, `/joint_states`, `/scan`, and Nav2. Don't run `joint_state_publisher` or a second bridge alongside the bringup (on a laptop use `model.launch.py publish_joint_states:=false`). The laptop and the Pi share `ROS_DOMAIN_ID=0`, so duplicates are possible across machines too.
- The MCU wire protocol (v1) is specified byte by byte in `ackermann_mcu_bridge/README.md`, including a CRC test vector. Any change must be applied consistently to `mcu_bridge_node.cpp`, both firmware copies, and that README.
- Encoder direction is normalized in the bridge (`left_encoder_sign=-1`, `right_encoder_sign=1` by default, measured on the car). The servo has no feedback, so front steering in `/joint_states` is never a measurement.
- `ackermann_odometry` (Python) only installs `config/slam.yaml` for mapping; the odometry node is `ackermann_odometry_cpp`.
- `ackermann_data_logger/config/topics.yaml` lists the recorded topics. Update it when topic names change.
