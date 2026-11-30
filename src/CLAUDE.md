# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

`AGENTS.md` in this directory holds the project rules and is authoritative. Its **Mandatory Change Control** section matters most: do not create, delete, rename, or move packages/files, and do not change dependencies, build systems, interfaces, or architecture, without explicit user approval. Some parts of `AGENTS.md` are out of date. `small-warehouse-world` no longer exists. The container name it gives (`elegant_jennings`) differs from the Compose name (`ros2_humble`). Run `docker ps --format '{{.Names}}'` to find the real one.

Most package READMEs are in Vietnamese and contain the detailed hardware and protocol contracts. Read them before you change a node's interface.

## Environment

- This is a ROS 2 Humble colcon workspace. The **workspace root is the parent directory** (`/home/ndtruong/ackermann`, which holds `build/`, `install/`, `log/`, and `maps/`), and the packages are here in `src/`. Run colcon from the root.
- The workspace runs inside Docker. The repo root is mounted at `/home/rosdev/ros2_ws` (see `../docker-compose.yml` and `../.devcontainer/`). Enter it with `docker exec -it <container> bash`.
- The target is a **physical robot** (Raspberry Pi 4 + ESP32-S3 + RPLIDAR A1). Gazebo is not used, so don't add simulation dependencies. The `sim_slam.launch.py` name is legacy: it now runs the real-hardware odometry with wall time.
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

Python packages (`ackermann_odometry`, `ackermann_navigation`, `ackermann_kinematics_py`) run ament flake8, pep257, and copyright tests.

Common launches. Run only one of `mapping` and `robot` at a time:

```bash
ros2 launch ackermann_description model.launch.py        # robot-only RViz; fixed frame base_footprint
ros2 launch ackermann_bringup mapping.launch.py          # SLAM mapping, teleop from the remote PC over /cmd_vel
ros2 launch ackermann_bringup robot.launch.py            # localization on a saved map + Nav2, no RViz
ros2 launch ackermann_data_logger record.launch.py [map_yaml:=...]
ros2 run ackermann_mcu_bridge mcu_bridge --ros-args -p port:=/dev/ttyS0 -p baud_rate:=460800
```

Save a map during mapping with the `/slam_toolbox/serialize_map` service. `robot.launch.py` loads `/home/rosdev/ros2_ws/src/maps/my_map` by default (from `ackermann_navigation/config/slam.yaml`). Override it with `slam_map_file:=<path without extension>`.

The ESP32 firmware (`ackermann_mcu_bridge/firmware/`) is **not** part of colcon. Build it with PlatformIO (`platformio.ini`, env `esp32-s3-n16r8`) from `include/` and `src/`, or with the Arduino IDE from `ackermann_esp32s3/`. These two copies are **maintained separately and do not sync automatically**, so apply a firmware change to both.

## Architecture: data flow on the robot

```
/cmd_vel (Twist, m/s & rad/s)  ← teleop on the remote PC, or Nav2 (MPPI controller + SmacPlannerHybrid)
   → ackermann_kinematics (C++, exe `ackerman_kinematic`)
       → /steering_controller/commands  [L,R front angles, rad]
       → /wheel_velocity_controller/commands [L,R rear wheel rad/s]
   → ackermann_mcu_bridge (C++, exe `mcu_bridge`) — collapses the two angles into one center steering angle,
       sends a 24-byte COBS+CRC16 drive packet every 50 ms over UART (/dev/ttyS0, 460800)
   → ESP32-S3 firmware (motors, single servo, watchdog)

ESP32 telemetry (74-byte COBS frame: encoder counts + ICM-20948 IMU)
   → mcu_bridge → /joint_states (rear wheels measured; front steering/wheel are *commanded/estimated*),
                  /imu/data, /imu/mag, /imu/temperature
   → ackermann_odometry_cpp (exe `ackermann_odometry`) → /odom + TF odom→base_footprint
        (rear-encoder speed; yaw rate blended with the newest gyro Z if within 20 ms)
sllidar_ros2 → /scan (frame `laser`) → slam_toolbox → /map + TF map→odom → Nav2 costmaps
```

How the launch files compose:
- `ackermann_bringup/mapping.launch.py` starts the bridge and LiDAR, then includes `ackermann_odometry/launch/sim_slam.launch.py`. That file includes `ackermann_description/model.launch.py` with `publish_joint_states:=false launch_rviz:=false`, starts the C++ odometry after 3 s and `async_slam_toolbox_node` after 6 s, using `ackermann_odometry/config/slam.yaml`. The bringup launch then adds the kinematics node.
- `ackermann_bringup/robot.launch.py` starts the bridge and LiDAR, then includes `ackermann_navigation/launch/bringup_localization.launch.py`. That file reuses `sim_slam.launch.py` with `localization_slam_toolbox_node` and `ackermann_navigation/config/slam.yaml`, adds kinematics, and starts `nav2_bringup.launch.py` after 15 s. slam_toolbox serves `/map`; don't add a separate `map_server`.
- The `wheelbase` launch argument (default `0.3187`) is passed to the URDF xacro, the kinematics node, and the bridge. Keep geometry consistent across URDF, kinematics, the bridge, and odometry. Shared values: rear track `0.3118`, wheel radius `0.063`, steering axis offset `0.0369`, max steering `0.261799` rad, max wheel speed 20 rad/s.

Invariants to preserve:
- Exactly **one** publisher each of `odom→base_footprint`, `/joint_states`, `/scan`, and Nav2. Don't run `joint_state_publisher`, a second bridge, or the legacy Python `ackermann_odometry/odom_node.py` alongside the bringup. The laptop and the Pi share `ROS_DOMAIN_ID=0`, so duplicates are possible across machines too.
- The MCU wire protocol (v1) is specified byte by byte in `ackermann_mcu_bridge/README.md`, including a CRC test vector. Any change must be applied consistently to `mcu_bridge_node.cpp`, both firmware copies, and that README.
- Encoder direction is normalized in the bridge (`left_encoder_sign=1`, `right_encoder_sign=-1` by default). The servo has no feedback, so front steering in `/joint_states` is never a measurement.
- `ackermann_kinematics_py` and `ackermann_odometry` (Python) are older versions of the C++ nodes. The launches use the C++ executables.
- `ackermann_data_logger/config/topics.yaml` lists the recorded topics. Update it when topic names change.
