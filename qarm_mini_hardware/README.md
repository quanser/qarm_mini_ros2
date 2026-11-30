# qarm_mini_hardware

ROS 2 Humble hardware interface for the QArm Mini. A lifecycle node,
`qarm_mini_hardware_interface`, exchanges joint state and commands with the `qarm_mini_driver`
QUARC RT model over a Quanser Persistent Stream. A second node, `qarm_mini_camera`, publishes the
colour CSI camera image. Both run on the QBot Platform computer, together with the RT model.

## Safety

- **Commands are disabled by default.** Configuring and activating the node only opens the stream
  and publishes feedback. To move the arm, call `~/enable_commands` with `true`, then publish an arm
  command, a gripper command, or both. They are independent: the part you do not command holds its
  last sent value.
- **The launch file does not start the RT model** (`start_rt:=false`). The RT model sends the arm
  to its home pose as soon as it starts, before any ROS command. See
  [docs/stream_protocol.md](docs/stream_protocol.md#model-behaviour-with-no-client).
- Watchdogs: sending stops after `command_timeout` without a new command; commands auto-disable
  after `feedback_timeout` without feedback, on deactivate, and on cleanup.
- Joint commands outside the model's saturation limits, and commands the RT model would silently
  replace with its home pose, are rejected rather than sent.

## Quick start

```bash
# 1. Start the RT model yourself (arm clear of obstacles), or pass start_rt:=true
# 2. Launch the node (configures and activates; commands stay disabled)
ros2 launch qarm_mini_hardware hardware.launch.py

# 3. Watch feedback
ros2 topic echo /qarm_mini/joint_states

# 4. Enable commands and send a joint target plus a gripper target
ros2 service call /qarm_mini_hardware_interface/enable_commands std_srvs/srv/SetBool "{data: true}"
ros2 topic pub --once /qarm_mini/gripper_command std_msgs/msg/Float64 "{data: 0.1}"
ros2 topic pub --once /qarm_mini/joint_trajectory_command trajectory_msgs/msg/JointTrajectory \
  "{joint_names: [joint_1, joint_2, joint_3, joint_4], points: [{positions: [1.0, 2.0, -1.5, 2.0]}]}"

# 5. Disable
ros2 service call /qarm_mini_hardware_interface/enable_commands std_srvs/srv/SetBool "{data: false}"
```

A single `--once` command is sent for `command_timeout` (0.5 s) and then sending stops; the RT
model keeps the last packet. Publish continuously (`-r 10`) to keep streaming.

Note the RT model's home substitution: a joint target whose absolute values sum to at most pi is
replaced by home `[0, pi/2, -pi/2, pi/2]` inside the model, so the node rejects it. Example step 4
uses a target with absolute sum 6.5.

## Lifecycle

| Transition | Effect |
|---|---|
| configure | read parameters, `pstream_connect`, create topics, service and (stopped) timer |
| activate | start the loop; publish feedback; commands still disabled |
| deactivate | disable commands, stop the loop |
| cleanup / shutdown / error | disable commands, `pstream_close`, release everything |

Manual control: launch with `auto_activate:=false`, then
`ros2 lifecycle set /qarm_mini_hardware_interface configure` and `... activate`.

## Interfaces

Details in [docs/ros_interfaces.md](docs/ros_interfaces.md).

| | Topic | Type |
|---|---|---|
| pub | `qarm_mini/joint_states` | `sensor_msgs/JointState` |
| pub | `qarm_mini/gripper_state` | `std_msgs/Float64MultiArray` `[position, speed]` |
| pub | `qarm_mini/end_effector_position` | `geometry_msgs/PointStamped` |
| pub | `qarm_mini/commands_enabled` | `std_msgs/Bool` |
| sub | `qarm_mini/joint_trajectory_command` | `trajectory_msgs/JointTrajectory` |
| sub | `qarm_mini/end_effector_position_command` | `std_msgs/Float64MultiArray` `[x, y, z, gamma]` |
| sub | `qarm_mini/gripper_command` | `std_msgs/Float64` (0 to 1) |
| srv | `~/enable_commands` | `std_srvs/SetBool` |
| pub | `qarm_mini/camera/image` (+ image_transport subtopics) | `sensor_msgs/Image` `bgr8`, from `qarm_mini_camera` |

## Launch arguments

| Argument | Default | |
|---|---|---|
| `params_file` | `config/hardware.yaml` | |
| `driver_uri` | from params file | Stream Server URI |
| `namespace` | empty | |
| `start_rt` | `false` | start the RT model with `quarc_run` |
| `rt_config` | `config/rt_model.yaml` | RT model name, executable, target URI and model arguments |
| `rt_executable` | from `rt_config` | overrides `rt_model.executable`; refused if the file is missing |
| `rt_target_uri` | from `rt_config` | overrides `rt_model.target_uri` |
| `rt_settle_delay` | `2.0` | seconds between `quarc_run -r` finishing and the node starting |
| `auto_activate` | `true` | configure and activate automatically |
| `configure_delay` | `3.0` | seconds before configure |
| `start_camera` | `true` | start the colour CSI camera node `qarm_mini_camera` |
| `camera_params_file` | `config/camera.yaml` | camera parameters |

The launch file holds no model-specific names. To run a different RT model, point `rt_config` at a
YAML file with the same `rt_model` keys (`name`, `executable`, `target_uri`, `model_args`).

The camera node does not use the RT model. It starts whatever `start_rt` is, and it exits with an
error (without affecting the hardware node) if the camera cannot be opened.

## Dependencies

ROS (rosdep): `rclcpp`, `rclcpp_lifecycle`, `rcl_interfaces`, `lifecycle_msgs`, `std_msgs`,
`std_srvs`, `geometry_msgs`, `sensor_msgs`, `trajectory_msgs`, `image_transport`, `launch`, `launch_ros`; tests use
`ament_cmake_gtest`, `ament_lint_auto`, `ament_lint_common`.

Quanser (install separately, not rosdep keys):

- Quanser SDK headers and the `quanser_communications`, `quanser_media`, `quanser_runtime` and
  `quanser_common` libraries. CMake searches `/usr/include/quanser`,
  `$QSDK_DIR`, `$QUARC_DIR`, or `-DQUANSER_INCLUDE_DIR=... -DQUANSER_LIBRARY_DIR=...`.
- QUARC runtime (`quarc_run`) and a licence, on the machine that runs the RT model.
- The built RT executable. See [rt/README.md](rt/README.md).

## Build and test

```bash
cd ~/ros2_ws && colcon build --packages-select qarm_mini_hardware
colcon test --packages-select qarm_mini_hardware && colcon test-result --verbose
```

`test/test_stream_protocol.cpp` checks packet sizes, field offsets, pack/unpack and the
substitution and limit rules without needing the SDK at run time (the package itself still needs
the SDK to configure).

## Files

```
include/qarm_mini_hardware/stream_protocol.hpp   wire layout, pack/unpack, checks (no SDK)
include/qarm_mini_hardware/stream_interface.hpp  pstream wrapper interface
src/stream_interface.cpp                         pstream_* calls
src/hardware_node.cpp                            lifecycle node
src/camera_node.cpp                              colour CSI camera node
launch/hardware.launch.py
config/hardware.yaml
config/camera.yaml
config/rt_model.yaml                             RT model file, QUARC target and arguments
rt/                                              built RT model and how to run it
docs/stream_protocol.md                          stream packet layout
docs/ros_interfaces.md
test/test_stream_protocol.cpp
```

## License

Apache-2.0. See [LICENSE](LICENSE).
