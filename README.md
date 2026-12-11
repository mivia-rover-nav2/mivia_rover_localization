# mivia_rover_localization

ROS 2 workspace dedicated to the **localization stack** of the **Mivia Rover** project.

This repository collects all packages required to estimate the rover pose from
Ultra-Wideband (UWB) measurements, including message definitions, sensor-to-pose
adaptation, EKF configuration, and a dedicated bringup package for orchestration.

The workspace is designed to be used **standalone** for localization development
and testing, or **included by a higher-level system bringup**.

---

## Workspace Structure

```

└── src
├────  dwm1001_msg
├────  ekf_configuration
├────  localization_adapter
└────  mivia_rover_localization_bringup

````

---

## Packages Overview

### `dwm1001_msg`
Defines custom ROS 2 messages used by the UWB stack  
(e.g., `Float64Stamped` for quality-aware measurements).

---

### `localization_adapter`
Provides the `pose_adapter_uwb_node`, which converts:
- UWB tag position (`geometry_msgs/PointStamped`)
- UWB quality indicator (`dwm1001_msg/Float64Stamped`)

into a `geometry_msgs/PoseWithCovarianceStamped` message compatible with
`robot_localization`.

The node also:
- applies a static tag offset in the robot frame,
- maps quality metrics into covariance values.

---

### `ekf_configuration`
Contains configuration and launch files for the
`robot_localization/ekf_node`, including a dedicated YAML parameter file.

---

### `mivia_rover_localization_bringup`
Top-level **localization bringup package**.

This package orchestrates the localization subsystem by launching and coordinating:
- `localization_adapter`
- `ekf_configuration`

It exposes a single entry-point launch file and is intended to be included by the
global system bringup.

---

## Requirements

- ROS 2 **Humble**
- Python ≥ 3.10
- `robot_localization`
- `message_filters`
- `tf2_ros`

---

## Build Instructions

From the root of the repository:

```bash
colcon build --symlink-install
source install/setup.bash
````

---

## Running the Localization Stack (Standalone)

To launch the complete localization stack:

```bash
ros2 launch mivia_rover_localization_bringup mivia_rover_localization.launch.py
```

### Examples

Disable the EKF and run only the UWB pose adapter:

```bash
ros2 launch mivia_rover_localization_bringup mivia_rover_localization.launch.py \
  enable_ekf:=false
```

Override the input quality topic:

```bash
ros2 launch mivia_rover_localization_bringup mivia_rover_localization.launch.py \
  input_quality_topic:=/uwb/quality
```

---

## UWB ↔ LiDAR calibration

The transform between the UWB anchor frame (`map`) and the LiDAR map frame (`lidar_map`)
must be measured again whenever the anchors move or the map changes. The tools and the
full procedure, from placing the anchors to the YAML, are in [tools/](tools/README.md).
