# Strawberry: autonomous mapping and navigation robot (ROS 2 Jazzy) with dynamic obstacle avoidance

Strawberry is a small differential-drive robot that maps an unknown space by itself, saves the map, then navigates on it while avoiding moving obstacles. It runs on a Raspberry Pi 5 (Ubuntu 24.04, ROS 2 Jazzy) with an Arduino GIGA R1 for real-time motor, encoder and IMU handling, and a YDLidar for scanning.

What it does:

- **Autonomous mapping.** Cartographer builds the map while a custom explorer picks the nearest reachable frontier, plans with A*, and drives there. It autosaves the map every 60 s and stops when nothing is left to explore.
- **Navigation on the saved map.** AMCL localizes on the map and Nav2 (Smac 2D planner, DWB controller) drives to goals clicked in RViz.
- **Moving-obstacle handling.** A predictor turns lidar tracks into predicted obstacle points that feed the local costmap.
- **Layered safety.** An Arduino watchdog, a bridge timeout and speed limits, a lidar collision monitor on every autonomous command path, and clearance checks in the planners.

## Repository layout

This repository is a ROS 2 `src` folder. Two packages live in it:

| Directory | ROS package | Contents |
| :-- | :-- | :-- |
| [`strawberry/`](strawberry/) | `strawberry` | URDF and meshes, Cartographer, Nav2 and collision-monitor config, launch files, the explorer (`custom_autonomy`), the grid/A*/frontier library, dynamic-obstacle predictor, keyboard teleop, RViz configs |
| [`strawberry_real_robot_jazzy/`](strawberry_real_robot_jazzy/) | `strawberry_real_robot_bringup` | Serial bridge to the Arduino, EKF, lidar parameters, hardware bringup launch, Arduino firmware |

The directory is `strawberry_real_robot_jazzy`, but the package name used by `ros2 launch` is `strawberry_real_robot_bringup`.

## Setup

Requires ROS 2 Jazzy on the robot (Ubuntu 24.04).

```bash
mkdir -p ~/ros2_ws && cd ~/ros2_ws
git clone https://github.com/IITIANAyush/ms616.git src
rosdep install --from-paths src --ignore-src -y
colcon build && source install/setup.bash
```

The YDLidar driver (`ydlidar_ros2_driver`, built on the YDLidar SDK) is not in this repository; build it in the same workspace. Flash [`strawberry_firmware.ino`](strawberry_real_robot_jazzy/arduino/strawberry_firmware.ino) to the Arduino GIGA R1 before the first run.

## Run it

```bash
# Terminal 1, always first: Arduino bridge, URDF TF, EKF, lidar
ros2 launch strawberry_real_robot_bringup real_robot_bringup.launch.py

# Terminal 2, either autonomous mapping (saves ~/ros2_ws/maps/strawberry_map.pgm/.yaml)
ros2 launch strawberry custom_autonomous_mapping.launch.py
# or navigation on the saved map, with RViz
ros2 launch strawberry dynamic_nav.launch.py

# Manual driving and bench tests
ros2 run strawberry wasd_teleop
```

Before the first drive, calibrate motor direction, encoder and IMU signs, and ticks per revolution. All of those settings live in [`config/robot_hardware.yaml`](strawberry_real_robot_jazzy/config/robot_hardware.yaml). The step-by-step procedure, the launch-file reference, flowcharts of each stack, the TF tree and a troubleshooting table are in [`strawberry/README.md`](strawberry/README.md).

## Software overview

```
Arduino GIGA ──serial──▶ serial_sensor_bridge ──▶ /wheel/odom, /imu/data_raw ──▶ EKF ──▶ /odometry/filtered
YDLidar ──▶ /scan
mapping:    /scan + /odometry/filtered ─▶ Cartographer ─▶ /map ─▶ custom_autonomy ─▶ collision_monitor ─▶ /cmd_vel
navigation: map file ─▶ map_server + AMCL ─▶ Nav2 ─▶ velocity_smoother ─▶ collision_monitor ─▶ /cmd_vel
```

`custom_autonomy` replaces the Nav2 planner and controller during mapping. It builds a clearance grid in which unknown cells are never driven through, selects frontier clusters of at least 6 cells, plans with A*, rotates in place and then follows each segment, and replans if the robot drifts more than 18 cm off the path.

## Tests

```bash
colcon test --packages-select strawberry
```

This runs unit tests for the grid, A* and frontier library (`custom_navigation_core.py`). Everything that needs the robot or a simulator is tested by running it.

## History

An earlier version of this repository held a Gazebo simulation package (`ms616`) with slam_toolbox, a reactive obstacle-avoidance controller and simulated moving obstacles. It remains in the git history under the tag `ms616-gazebo-sim-v1`.
