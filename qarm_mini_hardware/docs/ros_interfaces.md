# ROS interfaces

Node: `qarm_mini_hardware_interface` (`rclcpp_lifecycle::LifecycleNode`). Topic names are relative,
so a launch `namespace` prefixes them. All topics use QoS depth 10 (reliable, volatile) except
`commands_enabled`, which is depth 1, transient local.

## Published (only while active)

| Topic | Type | Content | Rate | Frame |
|---|---|---|---|---|
| `qarm_mini/joint_states` | `sensor_msgs/JointState` | 4 joints: position (rad, RT idx 0-3), velocity (rad/s, idx 8-11). `effort` empty: currents are not in the stream | per RT packet, about 30 Hz | none |
| `qarm_mini/gripper_state` | `std_msgs/Float64MultiArray` | `[position, speed]` (RT idx 4, 12), units as labelled in the model (%, %/s) | about 30 Hz | none |
| `qarm_mini/end_effector_position` | `geometry_msgs/PointStamped` | EE position from the RT model's forward kinematics (idx 5-7), m | about 30 Hz | `base_frame_id` (default `base_link`, the model's frame {0}) |
| `qarm_mini/commands_enabled` | `std_msgs/Bool` | whether actuator commands are enabled | on change | none |

No orientation is published. The model computes `R0e` but does not send it.

## Subscribed (configured; acted on only while commands are enabled)

| Topic | Type | Effect |
|---|---|---|
| `qarm_mini/joint_trajectory_command` | `trajectory_msgs/JointTrajectory` | Mode 0. Uses `points[0].positions` only; no interpolation. If `joint_names` is set, values are matched by name; otherwise exactly 4 positions in order |
| `qarm_mini/end_effector_position_command` | `std_msgs/Float64MultiArray` | Mode 1. `data = [x, y, z, gamma]` in m and rad, base frame |
| `qarm_mini/gripper_command` | `std_msgs/Float64` | Gripper position 0 to 1 |

A plain array is used for the EE command because the model takes a position and a single wrist
angle, not a full orientation, so `PoseStamped` would need a quaternion-to-gamma conversion that
the model does not define.

Commands received while disabled are dropped, not queued.

## Service

| Name | Type | Effect |
|---|---|---|
| `~/enable_commands` | `std_srvs/SetBool` | `true`: enable, if active and feedback is fresh. Clears stored commands. `false`: disable and stop sending |

## Sending rules

A packet is sent on a loop iteration only when all hold:

1. The node is active.
2. Commands are enabled.
3. Feedback is younger than `feedback_timeout` (otherwise commands auto-disable).
4. An arm command (joint or EE), a gripper command, or both have been received since enabling.
5. The newest command is younger than `command_timeout` (otherwise sending stops and the RT model
   keeps the last packet it received).

Joint commands are rejected (never sent) if non-finite, outside `joint_lower_limits` /
`joint_upper_limits`, or, with `reject_rt_substituted_commands`, if the RT model would replace them
with the home pose. EE commands are rejected if non-finite or would be replaced with the safe EE
pose. Gripper commands outside [0, 1] are rejected.

Arm and gripper commands are independent. Every packet carries both, so the part without a
command since enabling repeats the last value the node sent. If nothing has been sent since the
stream was opened (configure), that is the RT model's idle command: joint mode at the home pose
`[0, pi/2, -pi/2, pi/2]` and gripper 0, which is what the RT model is already doing with no client.
The last sent packet is kept across disable/enable and reset on configure. If the RT model is
restarted without reconfiguring the node, this record is stale; cleanup and configure after
restarting the model.

## Parameters

See `config/hardware.yaml`. All are read on configure.

| Name | Default |
|---|---|
| `driver_uri` | `tcpip://localhost:18888` |
| `loop_period_ms` | 10 |
| `joint_names` | `[joint_1, joint_2, joint_3, joint_4]` |
| `base_frame_id` | `base_link` |
| `command_timeout` | 0.5 s |
| `feedback_timeout` | 0.5 s |
| `joint_lower_limits` | `[-pi/2, 0, -3pi/4, 0]` |
| `joint_upper_limits` | `[5pi/4, pi, 0, 3pi/4]` |
| `reject_rt_substituted_commands` | true |

## Camera node (`qarm_mini_camera`)

A separate, plain (non-lifecycle) node that reads the colour CSI camera with the Quanser
`video_capture` API at `video://localhost:<camera_num>`. It does not use the RT model or the
Stream Server, and has no effect on the arm.

| Topic | Type | Content | QoS |
|---|---|---|---|
| `qarm_mini/camera/image` | `sensor_msgs/Image` | `bgr8`, `frame_width` x `frame_height`, published only when a new frame arrives | sensor data (best effort) |

The topic is published through `image_transport`, so `compressed` and other installed transports
are available as subtopics. No `camera_info` is published: `video_capture` does not report
intrinsics, and no calibration for this camera exists yet.

Parameters (`config/camera.yaml`, read once at startup): `camera_num` (0), `frame_width` (640),
`frame_height` (400), `frame_rate` (120.0), `image_topic`, `frame_id` (`qarm_mini_camera`).
The camera accepts only certain size and rate combinations (width x height @ frame rate):
640x400@210, 640x480@180, 1280x720@130, 1280x800@120. If the camera cannot be
opened with the requested combination, the node exits with an error.

## Not included

- Joint speed, current and EE twist commands: the model has no such inputs.
- Joint currents/effort: computed in the model but terminated, not streamed.
- TF broadcasting and URDF: the package does not include a robot description.
- `ros2_control` plugin: the package uses a plain lifecycle node.
