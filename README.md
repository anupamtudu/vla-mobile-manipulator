# VLA-Enabled Mobile Manipulator (Isaac Sim + ROS 2 Jazzy)

[![ROS 2 Jazzy CI](https://github.com/anupamtudu/vla-mobile-manipulator/actions/workflows/ci.yml/badge.svg)](https://github.com/anupamtudu/vla-mobile-manipulator/actions/workflows/ci.yml)

Autonomous mobile manipulation pipeline combining a **Nova Carter** base and a **7-DoF Franka Panda** manipulator for semantic pick-and-place in unknown environments.

## System Stack
- **OS & Middleware:** Ubuntu 24.04 LTS, ROS 2 Jazzy
- **Simulator:** NVIDIA Isaac Sim 6.2.0
- **Navigation & Mapping:** Nav2 (MPPI controller, AMCL, `collision_monitor`), `slam_toolbox`, custom LiDAR `scan_sanitizer`
- **Control & Testing:** C++17 (`ament_cmake`), GoogleTest, `ament_flake8`, GitHub Actions CI (`ros:jazzy-ros-base`)
- **Hardware Baseline:** NVIDIA RTX 5060 Ti (16 GB VRAM)

## Roadmap

| Version | Milestone | Target Capabilities | Status |
| :--- | :--- | :--- | :--- |
| **`v0.1.0`** | **Base & 2D SLAM** | Nova Carter teleop, `/odom` + `/tf` graphs, `slam_toolbox` mapping | Completed |
| **`v0.2.0`** | **Manipulator & C++17 Core** | Franka mount, unified `/joint_states` + `/joint_command`, URDF/TF tree, C++17 joint controller (`ament_cmake`), GTests & CI | Completed |
| **`v0.3.0`** | **Autonomous Navigation** | Standalone `mobile_manipulator_navigation` package, Nav2 (MPPI + AMCL + `collision_monitor`), `scan_sanitizer`, unified mapping/navigation launch stack | Completed |
| **`v0.4.0`** | **Arm Motion Planning** | MoveIt 2 setup, collision-aware trajectory execution, and custom C++17 kinematics/IK | In Progress |
| **`v0.5.0`** | **RGB-D Perception & Pick-and-Place** | RGB-D 3D object localization and deterministic closed-loop pick-and-place | Planned |
| **`v0.6.0`** | **VLA Policy & Safety Watchdog** | Automated LeRobot data collection, ACT/SmolVLA fine-tuning, and C++ safety watchdog | Planned |

## Progress Log

### `v0.3.0` — Autonomous Navigation
- [x] Built standalone `mobile_manipulator_navigation` ROS 2 package (`config/`, `launch/`, `maps/`, `scripts/`) and migrated `nova_slam_params.yaml` into package config
- [x] Implemented `scan_sanitizer.py` to filter raw `/sim_2d_lidar/scan` noise/self-hits and publish `/sim_2d_lidar/scan_clean` for both SLAM and Nav2
- [x] Configured Nav2 (`nav2_params.yaml`) with MPPI local control (`FollowPath`), AMCL automatic spawn localization (`set_initial_pose`), global/local costmaps, and `collision_monitor` (`PolygonStop` on `/sim_2d_lidar/scan_clean`)
- [x] Packaged static warehouse occupancy map (`maps/warehouse_scene_180.yaml`) for autonomous localization and corridor/maze traversal
- [x] Created unified launch files: `navigation.launch.py` (includes `display.launch.py`, `scan_sanitizer.py`, and `nav2_bringup` with optional `use_display:=false`) and `mapping.launch.py` (`slam_toolbox`, `scan_sanitizer.py`, and gamepad teleop)
- [x] Verified end-to-end autonomous navigation across the warehouse

<p align="center">
  <img src="media/nav2_autonomous_navigation_demo.gif" alt="Nav2 MPPI Autonomous Navigation in Isaac Sim 6.2.0 and RViz2" width="650" /><br>
  <em>Autonomous Nav2 MPPI navigation in NVIDIA Isaac Sim 6.2.0 and RViz2.</em>
</p>

<p align="center">
  <img src="ros2_ws/src/mobile_manipulator_navigation/maps/warehouse_scene_180.png" alt="Warehouse 2D Occupancy Map from Isaac Sim" width="500" /><br>
  <em>Static 2D occupancy grid (<code>warehouse_scene_180.yaml</code>) generated with NVIDIA Isaac Sim's Occupancy Map Generator (Z-sliced to capture maze partitions, columns, forklifts, and workstation footprints cleanly at LiDAR height).</em>
</p>

### `v0.2.0` — Manipulator & C++17 Core
- [x] Mounted Franka Panda (`panda_link0`) onto Nova Carter (`chassis_link`) via `FixedJoint` at `(X: -0.19 m, Z: 0.48 m)`
- [x] Configured multi-height pick-and-place warehouse workspace (two low arched tables + one taller packing workbench)
- [x] Wired unified ROS 2 `/joint_states` (16-DOF) and `/joint_command` Action Graph (`/World/ROS_Franka_Joints`) for Nova Carter + Franka Panda
- [x] Built `mobile_manipulator_description` (combined URDF/Xacro + `robot_state_publisher` for live `panda_*` TF frames)
- [x] Built `mobile_manipulator_control` (pure C++17 `JointLimiter` library, 20 Hz `JointControllerNode`, `franka_joint_limits.yaml`, and `joint_controller.launch.py`)
- [x] Added unit and ROS 2 node GTest suites (22 passing checks) and GitHub Actions ROS 2 Jazzy CI

<p align="center">
  <img src="media/franka_joint_controller_demo.gif" alt="C++17 JointControllerNode Demo in Isaac Sim 6.2.0" width="650" /><br>
  <em>Live <code>JointControllerNode</code> demo in Isaac Sim 6.2.0: <code>ready</code> preset &rarr; out-of-range target (9.9 rad) clamped to safe limit + gripper open &rarr; invalid base-joint command rejected &rarr; return to <code>home</code>.</em>
</p>

<p align="center">
  <img src="media/rviz_unified_urdf_tf.png" alt="Unified Nova Carter and Franka Panda URDF and TF Tree in RViz2" width="650" /><br>
  <em>Unified Nova Carter + Franka Panda URDF and live TF2 tree visualized in RViz2.</em>
</p>

<p align="center">
  <img src="media/warehouse_multi_height_layout.png" alt="Multi-Height Warehouse Layout" width="650" /><br>
  <em>Multi-height pick-and-place environment with two low arched tables and one taller packing workbench.</em>
</p>

### `v0.1.0` — Base & 2D SLAM
- [x] Nova Carter teleoperation and working `/odom` + `/tf` Action Graphs (`odom -> base_link`)
- [x] Real-time 2D SLAM (`slam_toolbox`) using single `front_RPLidar` (`/sim_2d_lidar/scan`)
- [x] Saved warehouse occupancy grid (`maps/warehouse_map.pgm`)

<p align="center">
  <img src="media/warehouse_simulation.png" alt="Nova Carter in NVIDIA Isaac Sim" width="650" /><br>
  <em>NVIDIA Isaac Sim 6.2.0 running the custom <code>warehouse_scene.usda</code> with Nova Carter.</em>
</p>

<p align="center">
  <img src="media/warehouse_map.jpg" alt="Warehouse 2D SLAM Map" width="500" /><br>
  <em>2D occupancy grid generated with <code>slam_toolbox</code> using Nova Carter's front RPLidar.</em>
</p>

## Quick Start

1. **Build & Run Automated Tests (No Isaac Sim Required):**
   ```bash
   source /opt/ros/jazzy/setup.bash
   cd ros2_ws
   colcon build --symlink-install --cmake-args -DBUILD_TESTING=ON
   source install/setup.bash
   colcon test --event-handlers console_direct+
   colcon test-result --verbose
   ```

2. **Launch Simulation:** Open `sim/scenes/warehouse_scene.usda` in NVIDIA Isaac Sim 6.2.0 (requires local NVIDIA Isaac Sim 6.2 asset pack) and press **Play**.

3. **Run Autonomous Navigation (Nav2 MPPI + AMCL + RViz2):**
   ```bash
   source ros2_ws/install/setup.bash
   ros2 launch mobile_manipulator_navigation navigation.launch.py
   ```
   AMCL auto-localizes at Nova Carter's default spawn pose—select **2D Goal Pose** in RViz2 to send autonomous navigation targets. Pass `use_display:=false` to run headless without launching `display.launch.py`.

4. **Run Live 2D SLAM Mapping (Joystick or Keyboard Teleop):**
   ```bash
   source ros2_ws/install/setup.bash
   # Default: gamepad/joystick teleop
   ros2 launch mobile_manipulator_navigation mapping.launch.py teleop:=joystick

   # Or keyboard teleop (opens a dedicated terminal window for keystrokes)
   ros2 launch mobile_manipulator_navigation mapping.launch.py teleop:=keyboard
   ```
   Pass `teleop:=none` to run `slam_toolbox` and `scan_sanitizer` without launching a teleop node. Run Step 6 (`display.launch.py`) in a second terminal to visualize the live map and robot model in RViz2.

5. **Run C++17 Arm Joint Controller:**
   ```bash
   source ros2_ws/install/setup.bash
   ros2 launch mobile_manipulator_control joint_controller.launch.py
   ```
   Switch presets or test joint-limit clamping from a second sourced terminal:
   ```bash
   ros2 topic pub --once /arm_preset std_msgs/msg/String "{data: 'ready'}"
   ros2 topic pub --once /arm_joint_target sensor_msgs/msg/JointState \
     "{name: ['panda_joint1', 'panda_finger_joint1', 'panda_finger_joint2'], position: [9.9, 0.04, 0.04]}"
   ros2 topic pub --once /arm_preset std_msgs/msg/String "{data: 'home'}"
   ```

6. **Visualize Robot Description Standalone (`URDF` + `TF` Only):**
   ```bash
   source ros2_ws/install/setup.bash
   ros2 launch mobile_manipulator_description display.launch.py
   ```

## License & Third-Party Assets
Original code and configurations in this repository are licensed under the [Apache-2.0 License](LICENSE). NVIDIA Isaac Sim environments and robot USD assets remain under their respective licenses and are not redistributed here.

## Author
**Anupam Tudu** — [GitHub](https://github.com/anupamtudu) · [LinkedIn](https://www.linkedin.com/in/anupamtudu/)