# qarm_mini_ros2

ROS 2 packages for the Quanser QArm Mini. The arm is driven by the QUARC real-time model `qarm_mini_driver`, built for the QBot Platform target (`linux_qbot_platform`). For more information about the QArm Mini, its user manual and quick start guides, refer to the [Quanser Academic Resources](https://github.com/quanser/Quanser_Academic_Resources/tree/dev-windows/3_user_manuals/qarm_mini).

| Package | Runs on | Purpose |
|---|---|---|
| [qarm_mini_hardware](qarm_mini_hardware) | The computer that runs the QUARC model (QBot Platform) | Lifecycle node `qarm_mini_hardware_interface`: stream client between ROS 2 topics and the `qarm_mini_driver` model. It publishes joint, gripper and end-effector feedback, and sends joint, end-effector and gripper commands once commands are enabled. Also contains the colour camera node `qarm_mini_camera`, and can start / stop the model with `quarc_run`. |

```mermaid
flowchart LR
  subgraph HOST["QBot Platform computer"]
    APP["Your ROS 2 nodes<br/>(commands, perception)"]
    HWN["qarm_mini_hardware_interface<br/>lifecycle node"]
    CAMN["qarm_mini_camera"]
    RT["QUARC model<br/>qarm_mini_driver"]
  end
  ARM[("QArm Mini")]
  CAM[("Colour CSI camera")]
  APP -- "qarm_mini/*_command" --> HWN
  HWN -- "qarm_mini/joint_states, gripper_state,<br/>end_effector_position" --> APP
  HWN -- "Quanser stream client<br/>tcpip://localhost:18888" --> RT
  RT --> ARM
  CAM --> CAMN
  CAMN -- "qarm_mini/camera/image" --> APP
```

## Safety

The arm can move as soon as the QUARC model starts, before any ROS 2 command is sent: with no client connected, the model drives the arm to its home pose. For this reason:

- The launch file does not start the model by default (`start_rt:=false`). Start it yourself with the arm clear of obstacles, or pass `start_rt:=true`.
- Commands are disabled when the node starts. Configuring and activating the node only opens the stream and publishes feedback. Call the `~/enable_commands` service before publishing commands.
- Sending stops when commands stop arriving (`command_timeout`, 0.5 s), and commands are disabled automatically when feedback stops (`feedback_timeout`, 0.5 s).
- Joint commands outside the model's joint limits, and commands the model would replace with its home pose, are rejected.

Details are in [qarm_mini_hardware/README.md](qarm_mini_hardware/README.md#safety).

## Compatibility

| | QBot Platform computer |
|---|---|
| OS | Ubuntu with ROS 2 Humble |
| ROS 2 | Humble |
| Build tools | colcon, CMake 3.8 or later, a C++17 compiler |
| Python | The Python 3 of the ROS 2 distribution |

Notes:
- The node and the QUARC model talk over `tcpip://localhost:18888`, so by default both run on the same computer. To run the node on another machine, set `driver_uri` to the model host's address; the model's Stream Server URI may also need to listen on a non-loopback interface (see [qarm_mini_hardware/rt/README.md](qarm_mini_hardware/rt/README.md)).
- Other ROS 2 nodes can run on a separate computer. Both computers need the same `ROS_DOMAIN_ID` and must be able to discover each other (same network, multicast allowed).

## Required software

| Software | Needed by | Notes |
|---|---|---|
| ROS 2 Humble (`rclcpp`, `rclcpp_lifecycle`, `rcl_interfaces`, `lifecycle_msgs`, `std_msgs`, `std_srvs`, `geometry_msgs`, `sensor_msgs`, `trajectory_msgs`, `image_transport`, `launch`, `launch_ros`) | `qarm_mini_hardware` | Install with `rosdep install --from-paths src --ignore-src -y`. |
| Quanser SDK: headers in `/usr/include/quanser`, `libquanser_communications`, `libquanser_media`, `libquanser_runtime`, `libquanser_common` | `qarm_mini_hardware_interface`, `qarm_mini_camera` | Not a rosdep key. `QUANSER_INCLUDE_DIR` / `QUANSER_LIBRARY_DIR` (or `$QSDK_DIR`, `$QUARC_DIR`) override the paths for other installs. |
| QUARC runtime with `quarc_target_manager` running, and a licence | the `qarm_mini_driver` model | Provides `quarc_run`. |
| Built model `qarm_mini_driver.rt-linux_qbot_platform` | `qarm_mini_hardware` | Included in [qarm_mini_hardware/rt](qarm_mini_hardware/rt). See [qarm_mini_hardware/rt/README.md](qarm_mini_hardware/rt/README.md) for how it is started and stopped. |
| `python3-yaml` | `hardware.launch.py` | Reads `config/rt_model.yaml`. |

## Build

Clone the repository into the `src` folder of a colcon workspace on the QBot Platform computer:

```bash
cd ~/ros2_ws/src && git clone https://github.com/quanser/qarm_mini_ros2.git
cd ~/ros2_ws && rosdep install --from-paths src --ignore-src -y
colcon build --packages-select qarm_mini_hardware
source install/setup.bash
```

The build stops with an error when the Quanser SDK headers or libraries are not found.

To run the unit tests (packet layout and command checks; no model or arm needed):

```bash
colcon test --packages-select qarm_mini_hardware && colcon test-result --verbose
```

## Running

```bash
# 1. Start the qarm_mini_driver model with the arm clear of obstacles,
#    or add start_rt:=true to the launch command below.
# 2. Start the hardware node (it configures and activates itself; commands stay disabled)
#    and the camera node.
ros2 launch qarm_mini_hardware hardware.launch.py

# 3. Watch the feedback.
ros2 topic echo /qarm_mini/joint_states

# 4. Enable commands, then publish commands.
ros2 service call /qarm_mini_hardware_interface/enable_commands std_srvs/srv/SetBool "{data: true}"
```

The full walkthrough, including example joint and gripper commands, is in [qarm_mini_hardware/README.md](qarm_mini_hardware/README.md#quick-start).

## Documentation

- [qarm_mini_hardware/README.md](qarm_mini_hardware/README.md): quick start, lifecycle, launch arguments, safety.
- [qarm_mini_hardware/docs/ros_interfaces.md](qarm_mini_hardware/docs/ros_interfaces.md): topics, service, parameters, sending rules, camera node.
- [qarm_mini_hardware/docs/stream_protocol.md](qarm_mini_hardware/docs/stream_protocol.md): stream packet layout and how the model handles commands.
- [qarm_mini_hardware/rt/README.md](qarm_mini_hardware/rt/README.md): the QUARC model and running it with `quarc_run`.

## License

Apache-2.0. See [qarm_mini_hardware/LICENSE](qarm_mini_hardware/LICENSE).
