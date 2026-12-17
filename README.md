# SmartTemplate ROS 2

ROS 2 packages for the SmartTemplate, a three-degree-of-freedom Cartesian needle-guide robot. The repository contains the robot description, custom service and action interfaces, a C++ control node with an RQt GUI, and MoveIt 2 configuration. It supports both mock hardware and the Galil hardware interface.

The current `main` branch is intended for ROS 2 Jazzy.

## Repository contents

| Package | Purpose |
| --- | --- |
| `smart_template_cpp` | C++ control node, RQt GUI, launch file, controller configuration, and utility nodes |
| `smart_template_description` | Xacro/URDF model, meshes, Z-frame configurations, and RViz configuration |
| `smart_template_interfaces` | `Command` service and `MoveAndObserve` action |
| `smart_template_moveit_config` | MoveIt 2 planning, kinematics, controller, and RViz configuration |

## Requirements

- Ubuntu 24.04 with ROS 2 Jazzy
- ROS 2 Control and ROS 2 Controllers
- MoveIt 2
- Eigen3 and TinyXML2
- Python 3, RQt, and Qt bindings for the GUI
- Galil `gclib` and `galil_driver` only when `use_mock_hardware:=false`

Install the ROS packages available through APT:

```bash
sudo apt update
sudo apt install \
  ros-jazzy-ros2-control \
  ros-jazzy-ros2-controllers \
  ros-jazzy-moveit \
  ros-jazzy-rqt-gui \
  ros-jazzy-rqt-gui-py
```

Mock hardware requires neither `gclib` nor `galil_driver`. For real-hardware operation, install `gclib` and build a `galil_driver` installation that exports `galil_driver/GalilSystemHardwareInterface`. The driver owns the Galil connection.

## Build

```bash
source /opt/ros/jazzy/setup.bash

mkdir -p ~/smart_template_ws/src
cd ~/smart_template_ws/src
git clone https://github.com/maribernardes/ros2_smart_template_cpp.git

cd ~/smart_template_ws
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install
source install/setup.bash
```

Source `/opt/ros/jazzy/setup.bash` and the workspace `install/setup.bash` in every new terminal.

If your workspace also contains the separate `ros2_galil` repository, build only the SmartTemplate packages and their workspace dependencies for mock operation:

```bash
cd ~/ws_smart
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-up-to smart_template_cpp
source install/setup.bash
ros2 launch smart_template_cpp robot.launch.py use_mock_hardware:=true
```

This uses the normal C++ node with `mock_components/GenericSystem`, without building or loading the Galil driver.

## Launch the robot

The default launch uses mock hardware, starts the RQt GUI, and loads the stylet model with the nominal shaft hidden. RViz is disabled by default.

```bash
ros2 launch smart_template_cpp robot.launch.py
```

Common examples:

```bash
# Mock hardware with the standard URDF RViz display and no GUI
ros2 launch smart_template_cpp robot.launch.py \
  use_mock_hardware:=true gui:=false launch_rviz:=true

# SmartNeedle model with the nominal shaft hidden
ros2 launch smart_template_cpp robot.launch.py needle_type:=smartneedle

# Real Galil hardware
ros2 launch smart_template_cpp robot.launch.py use_mock_hardware:=false

# Calibration mode (joint limits are intentionally expanded)
ros2 launch smart_template_cpp robot.launch.py robot_mode:=calibration
```

### Launch arguments

| Argument | Default | Accepted values or purpose |
| --- | --- | --- |
| `robot_mode` | `default` | `default` or `calibration`. Calibration expands joint limits. |
| `needle_type` | `stylet` | `stylet` (120 mm) or `smartneedle` (200 mm) |
| `show_needle_shaft` | `false` | `true` shows the nominal straight shaft mesh |
| `zframe_config` | `default` | `default`, `test`, `new`, `old` |
| `use_mock_hardware` | `true` | `true` for `mock_components/GenericSystem` or `false` for the Galil interface |
| `launch_rviz` | `false` | Start the standard robot-description RViz configuration |
| `gui` | `true` | Start the SmartTemplate RQt plugin |
| `motion_controller` | `position_controller` | Use `position_controller` for GUI/node commands or `joint_trajectory_controller` for MoveIt |
| `description_package` | `smart_template_description` | Package containing the robot description |
| `description_file` | `smart_template.urdf.xacro` | Xacro file in the description package |
| `name` | `smart_template` | ROS 2 Control system name passed to Xacro |
| `controller_spawner_timeout` | `60` | Time in seconds each controller spawner waits for the controller manager |

The launch file starts:

- `robot_state_publisher`
- `world_pose_listener`, which publishes an identity transform from `world` to `base_link` at startup and updates it when a registration arrives on `/world_pose`
- `ros2_control_node`
- `smart_template_node`
- `joint_state_broadcaster`
- the selected motion controller (default: `position_controller`)
- the SmartTemplate RQt GUI and standard RViz display when enabled

### Changing needles

1. Stop the robot and shut down the launch before changing the physical needle.
2. Relaunch with the matching `needle_type`. This selects the mount offset, shaft mesh, and insertion limit for that needle.
3. Recalibrate the insertion home position after changing the physical needle. At zero insertion, `needle_link` marks the nominal tip at the front guide.

For example, to inspect the SmartNeedle model with the nominal shaft visible in mock hardware:

```bash
ros2 launch smart_template_cpp robot.launch.py \
  use_mock_hardware:=true gui:=false launch_rviz:=true \
  needle_type:=smartneedle show_needle_shaft:=true
```

Both needle types use the same mount mesh and provide a `needle` TF frame at the mount, with its +Z axis pointing toward the tip. `show_needle_shaft` controls the shaft visual only. Leave it at `false` when displaying the sensed SmartNeedle shape on its own.

## MoveIt 2

Start the robot/control stack first, then launch MoveIt in a second sourced terminal. Use matching `needle_type`, `robot_mode`, `zframe_config`, and `use_mock_hardware` values in both launches. Set `show_needle_shaft` in both launches if you want the same shaft display.

```bash
# Terminal 1
ros2 launch smart_template_cpp robot.launch.py \
  gui:=false motion_controller:=joint_trajectory_controller \
  needle_type:=smartneedle

# Terminal 2
ros2 launch smart_template_moveit_config moveit.launch.py \
  needle_type:=smartneedle
```

`moveit.launch.py` starts `move_group` and, by default, the MoveIt RViz configuration. Set `launch_rviz:=false` to run without MoveIt RViz.

The SmartTemplate GUI and node send direct position commands and require `motion_controller:=position_controller`. The GUI sliders are read-only position indicators. Use the Desired fields and Send button, or the step buttons, to move.

## ROS interfaces

Cartesian positions on `/desired_position` and joint positions on ROS topics are expressed in metres. The legacy action uses millimetres.

### Subscribed topics

| Topic | Type | Units and purpose |
| --- | --- | --- |
| `/joint_states` | `sensor_msgs/msg/JointState` | Joint positions in metres |
| `/desired_position` | `geometry_msgs/msg/PointStamped` | Desired Cartesian position in meters. Use `base_link` for robot-frame commands or `world` for scanner-frame commands. The node uses TF to transform world-frame commands into `base_link` before computing inverse kinematics. |
| `/desired_command` | `std_msgs/msg/String` | `HOME`, `RETRACT`, `ABORT`, or `RESUME` |
| `/world_pose` | `geometry_msgs/msg/TransformStamped` | Updated `world` to `base_link` transform with translation in metres |

### Published topics

| Topic | Type | Units and purpose |
| --- | --- | --- |
| `/position_controller/commands` | `std_msgs/msg/Float64MultiArray` | Joint position commands in metres |

### Services

| Service | Type | Purpose |
| --- | --- | --- |
| `/stage/command` | `smart_template_interfaces/srv/Command` | Send `HOME`, `RETRACT`, `ABORT`, or `RESUME` |

Example service call:

```bash
ros2 service call /stage/command \
  smart_template_interfaces/srv/Command "{command: HOME}"
```

### Action

| Action | Type | Purpose |
| --- | --- | --- |
| `/stage/move_and_observe` | `smart_template_interfaces/action/MoveAndObserve` | Deprecated. Retained for existing clients. Moves to a Cartesian target in `base_link` and reports position and error in millimetres. The result includes elapsed time in seconds. |

Example legacy action goal (`x`, `y`, `z`, and per-joint tolerance `eps` are in millimetres):

```bash
ros2 action send_goal --feedback \
  /stage/move_and_observe \
  smart_template_interfaces/action/MoveAndObserve \
  "{x: 0.0, y: 20.0, z: 0.0, eps: 0.3}"
```

## GUI

The RQt plugin displays current and desired joint positions in millimetres and provides:

- direct joint-position entry
- incremental horizontal, vertical, and insertion motion
- `HOME` and `RETRACT` commands
- `ABORT` and `RESUME` controls

If the GUI was disabled at launch, start it after the robot nodes are available:

```bash
rqt --standalone smart_template_gui --force-discover
```

## Current limitations

- `ABORT` sets the node's internal abort state, but the hardware-level Galil stop command is currently a placeholder in `smart_template_node.cpp`.
- The MoveIt launch file starts the planning components only. Start the ROS 2 Control stack separately.

## Safety

This software controls a needle-guide robot and is research software. Validate joint limits, coordinate frames, controller selection, and emergency-stop behaviour with mock hardware before connecting physical hardware. Do not rely on the current software `ABORT` command as a hardware emergency stop.