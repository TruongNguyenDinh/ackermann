# Repository Guidelines

## Project Structure &amp; Module Organization

This repository is a ROS 2 Humble workspace. Each top-level package is built independently with `colcon`:

- `ackermann_bringup` holds the two robot launches: `mapping.launch.py` (online mapping) and `robot.launch.py` (saved map + Nav2).
- `ackermann_description` contains URDF/Xacro, `model.launch.py`, RViz settings, and `config/robot.yaml` (the only place for robot dimensions).
- `ackermann_kinematics`, `ackermann_odometry_cpp`, and `ackermann_mcu_bridge` are the C++ nodes used on the robot. `ackermann_mcu_bridge/firmware/ackermann_esp32s3/` is the ESP32-S3 Arduino sketch (also built by PlatformIO).
- `ackermann_odometry` and `ackermann_navigation` hold SLAM and Nav2 configuration and launch files. `ackermann_kinematics_py` and `ackermann_msg` are legacy and unused.
- `ackermann_data_logger` records rosbag sessions; `sllidar_ros2` is the vendored RPLIDAR driver.
- `.devcontainer/` and `docker-compose.yml` (repository root) define the ROS development container.

Keep new code, tests, and assets inside their owning package.

## Build, Test, and Development Commands

Run commands from the workspace root in a ROS Humble environment, such as the provided container. Source ROS before building:

```bash
source /opt/ros/humble/setup.bash
rosdep install --from-paths . --ignore-src -r -y
colcon build
source install/setup.bash
```

`colcon build` builds all discovered packages; `rosdep` installs their declared dependencies. Run package tests with `colcon test`; inspect results with `colcon test-result --verbose`. Launch a component with `ros2 launch <package> <launch_file>.launch.py` (for example, `ackermann_description model.launch.py`).

## Docker Environment

The ROS 2 development environment runs inside an existing Docker container on the current machine.

- The Compose container is named `ros2_humble` (check with `docker ps -a --format '{{.Names}}'`).

- Start an interactive Bash session in the container with:

  ```bash
  docker exec -it ros2_humble bash
  ```

## Real Robot Visualization

- The target is a physical Ackermann robot; Gazebo is no longer part of the development or run workflow. Do not start Gazebo or make robot visualization depend on a Gazebo world/plugin.
- Use `ackermann_description/launch/model.launch.py` for a robot-only RViz view with `robot_state_publisher` and `joint_state_publisher`.
- To watch the real robot from a laptop while the Pi runs a bringup launch, use `model.launch.py publish_joint_states:=false`. Otherwise the laptop's `joint_state_publisher` publishes extra `/joint_states` messages without wheel speeds; the Pi's odometry rejects each one and restarts its timing, so robot motion is lost. Set RViz's fixed frame to `map` when localization is running.
- Keep the launch argument `map` available for future map integration. The default robot-only view does not load a map.
- Use `base_footprint` as RViz's fixed frame when no localization/map TF is running.


## Coding Style &amp; Naming Conventions

Follow the existing ROS 2 package layout and declared build type (`ament_cmake` or `ament_python`). Use four spaces for Python indentation, `snake_case` for Python modules/functions, and package-specific names consistent with neighboring code. Name tests `test_*.py`. Keep configuration in the package's `config/` directory and robot descriptions in `urdf/`. Python packages include ament flake8, pep257, and copyright checks; run `colcon test` after changes.

## Testing Guidelines

Add or update tests in the affected package's `test/` directory. The Python packages use pytest through ament; CMake packages use ament lint checks where configured. For launch, URDF, or simulation changes, build the workspace and perform a relevant launch or simulation smoke check when the environment supports it.

## Commit &amp; Pull Request Guidelines

The checkout does not include readable Git history, so no repository-specific commit pattern can be confirmed. Use concise, descriptive commit messages. Follow `small-warehouse-world/CONTRIBUTING.md`: keep changes focused, discuss significant work in an issue, ensure tests pass, and include a clear PR description with reproduction steps or relevant issue links. Include screenshots for visible simulation or RViz changes.

## Mandatory Change Control

**Do not modify the existing project structure without asking for and receiving explicit approval from the user.**

- Do not create, delete, rename, move, or reorganize existing packages, directories, or files without prior approval.

- Do not change package dependencies, build systems, interfaces, or architectural boundaries without prior approval when these changes affect the existing project structure or design.

- Do not replace the current architecture with a different one without explicit approval.

- Prefer minimal, targeted changes that preserve the existing structure and functionality.

- Before making a change that requires structural modifications, explain:

  1. Why the change is necessary.

  2. Which files, directories, or packages will be affected.

  3. What alternatives are available.

  4. The expected impact on existing functionality.

- Wait for explicit user approval before proceeding with any unapproved structural modification.

- If the task cannot be completed without changing the structure, stop and ask the user for permission.

- Do not interpret a general request to fix a bug, implement a feature, or improve the code as permission to restructure the project.

These restrictions apply to all source code, ROS 2 packages, URDF/Xacro files, launch files, configuration files, Docker files, and development environment settings.
