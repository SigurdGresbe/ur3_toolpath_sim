# UR3 MoveIt Toolpath Workspace

This repository contains a UR3 simulation workspace for ROS 2 + MoveIt 2. The main runtime package for file-driven testing is `ur3_toolpath_sim`, which reads a toolpath file and sends waypoint goals to MoveIt.

## Tested Environment

These are the versions verified during development:

- Ubuntu `24.04`
- ROS 2 `Jazzy Jalisco`
- MoveIt 2 for ROS 2 Jazzy

The instructions below are written for that setup. They should be portable to any computer running Ubuntu 24.04 with ROS 2 Jazzy installed.

## Repository Layout

- `UR3_controller_ROSjazzy-main/my_ur3`
  - UR3 robot description, meshes, xacro, and legacy launch/config files
- `moveit_config`
  - MoveIt configuration package for the UR3
  - Controller config: [moveit_controllers.yaml](moveit_config/config/moveit_controllers.yaml)
- `ur3_toolpath_sim`
  - File-based waypoint execution layer
  - Reads `CSV`, `JSON`, and `G-code`
  - Main launch file: [csv_toolpath_sim.launch.py](ur3_toolpath_sim/launch/csv_toolpath_sim.launch.py)

## What This Program Does

The main launch command is:

```bash
ros2 launch ur3_toolpath_sim csv_toolpath_sim.launch.py
```

That launch brings up:

- the UR3 robot description
- MoveIt `move_group`
- `ros2_control`
- RViz
- the waypoint executor node
- the toolpath visualizer node

The executor currently plans one waypoint at a time. By default it runs in `plan-only` mode, so it does not execute motion unless you explicitly enable execution.

## Important Note About JSON "Angles"

The current code does **not** read a JSON file of raw UR3 joint values such as:

```json
{"shoulder_pan_joint": 1.0, "shoulder_lift_joint": 0.5}
```

What it supports today:

- JSON waypoint files with `position` and optional `orientation_rpy`
- JSON waypoint files with `position` and optional quaternion
- G-code files with optional `A/B/C` tool angles

So:

- if your JSON contains Cartesian positions and tool orientation, it can be used directly
- if your JSON contains only the six robot joint angles, this repo does not execute that format yet

## Prerequisites

Install ROS 2 Jazzy and the base build tools:

```bash
sudo apt update
sudo apt install -y \
  ros-jazzy-desktop \
  python3-colcon-common-extensions \
  python3-rosdep \
  python3-vcstool
```

Install the main MoveIt and control dependencies used by this repo:

```bash
sudo apt install -y \
  ros-jazzy-moveit \
  ros-jazzy-moveit-py \
  ros-jazzy-moveit-configs-utils \
  ros-jazzy-ros2-control \
  ros-jazzy-ros2-controllers \
  ros-jazzy-controller-manager \
  ros-jazzy-joint-state-publisher \
  ros-jazzy-joint-state-broadcaster \
  ros-jazzy-joint-trajectory-controller \
  ros-jazzy-rviz2 \
  ros-jazzy-tf2-ros \
  ros-jazzy-xacro \
  ros-jazzy-warehouse-ros-sqlite
```

Optional:

```bash
sudo apt install -y ros-jazzy-warehouse-ros-mongo
```

Initialize `rosdep` once on a new machine:

```bash
sudo rosdep init
rosdep update
```

## Clone And Build

The most portable setup is to clone this repository into the `src` folder of a ROS 2 workspace.

```bash
mkdir -p ~/ur3_ws/src
cd ~/ur3_ws/src
git clone <your-repo-url>
cd ~/ur3_ws
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install
source install/setup.bash
```

Notes:

- `ros2 launch` uses the installed workspace in `install/`, not the source tree directly
- after changing source files, rebuild and source the workspace again
- if `rosdep` reports unrelated legacy dependencies from `my_ur3`, focus first on getting `my_ur3`, `moveit_config`, and `ur3_toolpath_sim` built

## Run A Simple Test

From the workspace root:

```bash
cd ~/ur3_ws
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 launch ur3_toolpath_sim csv_toolpath_sim.launch.py
```

This uses the bundled sample file and runs in safe `plan-only` mode.

To enable execution:

```bash
ros2 launch ur3_toolpath_sim csv_toolpath_sim.launch.py execute:=true
```

## Run With A JSON File

If your JSON contains waypoint positions and optional orientation angles:

```bash
ros2 launch ur3_toolpath_sim csv_toolpath_sim.launch.py \
  use_json:=true \
  json_file:=/absolute/path/to/your_file.json
```

Bundled example:

- [layered_sample.json](ur3_toolpath_sim/toolpaths/layered_sample.json)

Minimal supported structure:

```json
{
  "schema": "ur3_toolpath_sim.layered_toolpath.v1",
  "metadata": {
    "frame_id": "base_link",
    "position_units": "mm",
    "orientation_units": "rad",
    "position_offset_xyz": [0.45, 0.0, 0.20],
    "default_orientation_rpy": [0.0, 1.570796326795, 0.0]
  },
  "layers": [
    {
      "index": 0,
      "points": [
        {"position": [0.0, 0.0, 0.0], "orientation_rpy": [0.0, 1.5708, 0.0], "speed": 0.2},
        {"position": [20.0, 0.0, 0.0], "orientation_rpy": [0.0, 1.5708, 0.0], "speed": 0.2}
      ]
    }
  ]
}
```

## Run With G-code That Has Tool Angles

If your file contains `A`, `B`, `C` tool angles, they are already supported:

```bash
ros2 launch ur3_toolpath_sim csv_toolpath_sim.launch.py \
  use_gcode:=true \
  gcode_file:=/absolute/path/to/file.gcode
```

Bundled example:

- [slicer_sample.gcode](ur3_toolpath_sim/toolpaths/slicer_sample.gcode)

In G-code:

- `A` = roll
- `B` = pitch
- `C` = yaw
- these values are interpreted in degrees

## Using Files From Another Location

Any readable absolute path can be passed into the launch file.

Examples:

- local disk: `/home/user/toolpaths/part.json`
- external drive: `/media/user/drive/toolpaths/part.json`
- VM shared folder: `/mnt/hgfs/toolpaths/part.json`

Example launch:

```bash
ros2 launch ur3_toolpath_sim csv_toolpath_sim.launch.py \
  use_json:=true \
  json_file:=/absolute/path/to/part.json
```

## Useful Settings

Main executor settings:

- [csv_waypoint_executor.yaml](ur3_toolpath_sim/config/csv_waypoint_executor.yaml)

Important parameters:

- `execute`: `false` = plan only, `true` = execute
- `position_units`: currently set to `mm`
- `position_offset_xyz`: shifts slicer coordinates into the robot frame
- `default_orientation_rpy`: default tool orientation
- `max_waypoints`: limits how many points are used
- `waypoint_stride`: skips points to reduce density

This matters because the current executor plans **point-by-point**, so very dense paths can be slow.

## Helpful Commands

List the packages in the workspace:

```bash
colcon list
```

Capture the current TCP pose and print a JSON-style example:

```bash
ros2 run ur3_toolpath_sim capture_tcp_pose
```

If `ros2` cannot find a node or launch file after a source edit:

```bash
cd ~/ur3_ws
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
```

## If Your File Contains UR3 Joint Angles Only

The current executor sends MoveIt pose goals, not direct joint-space goals loaded from JSON.

If your JSON contains only joint angles, you currently have two options:

1. Convert the file into Cartesian waypoint JSON, CSV, or G-code.
2. Extend `ur3_toolpath_sim` with a joint-space executor that reads six joint values per waypoint.

## Relevant Source Files

- [csv_toolpath_sim.launch.py](ur3_toolpath_sim/launch/csv_toolpath_sim.launch.py)
- [csv_waypoint_executor.py](ur3_toolpath_sim/ur3_toolpath_sim/csv_waypoint_executor.py)
- [csv_loader.py](ur3_toolpath_sim/ur3_toolpath_sim/csv_loader.py)
- [csv_toolpath_format.md](ur3_toolpath_sim/docs/csv_toolpath_format.md)
- [moveit_controllers.yaml](moveit_config/config/moveit_controllers.yaml)
