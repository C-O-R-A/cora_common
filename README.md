# CORA Robot

![Status](https://img.shields.io/badge/status-in%20progress-yellow)

Common ROS 2 packages for the CORA robot and simulation.

## ROS 2 Topics

![Topics](assets/Topics.png)

## Packages

- `cora_bringup`: launches the robot stack.
- `cora_codi`: bridges the CoDI SDK to ROS 2.
- `cora_description`: legacy robot description assets.
- `cora_moveit`: MoveIt launch files and Python motion-planning nodes.
- `cora_msgs`: ROS 2 actions and messages used by CORA.
- `robot_description`: robot URDF, SRDF, and runtime configuration.

## Bringup

Launch the robot stack with:

```bash
ros2 launch cora_bringup bringup.launch.py
```

The bringup launch file starts CoDI and MoveIt. Its options include
`use_codi`, `hardware_type`, `launch_rsp`, and `use_sim_time`.

## MoveIt

`move.launch.py` starts the MoveIt `move_group` server and the supporting
robot-state, controller, and RViz nodes. MoveItPy is optional and can be
enabled with `use_moveitpy:=true`; Servo can be enabled with
`use_servo:=true`.

Both launch files use `robot_description` as the default configuration
package. The package provides the robot model, semantic description, and
MoveIt/controller configuration.
