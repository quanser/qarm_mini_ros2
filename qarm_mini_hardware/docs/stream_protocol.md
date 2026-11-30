# QArm Mini stream protocol

The data exchanged between `qarm_mini_hardware_interface` (client) and the `qarm_mini_driver` QUARC model (server) over a Quanser Persistent Stream.

## Endpoint

| Field | Value | Model block |
|---|---|---|
| Server | QUARC model, `Stream Server` block | `quarc_library/Communications/Basic/Stream Server` |
| Client | ROS 2 node, `pstream_connect` | |
| URI | `tcpip://localhost:18888` | Stream Server `uri` |
| Byte order | little endian | Stream Server `byte_order` |
| Buffers | send / receive 1460 bytes, FIFO 1000 | Stream Server parameters |
| Send / receive policy | send most recent, receive most recent, minimum latency | Stream Server parameters |
| Dimensions | fixed size | `send_dimensions` / `receive_dimensions` off |
| Sample time | 1/30 s (about 30 Hz), the model's fixed step | Stream Server `sample_time` |
| Element type | `double` (8 bytes) | Stream Server data type inherited from the connected blocks |
| Framing | fixed-length packets of doubles, no header | |

## ROS -> model packet (10 x float64, 80 bytes)

Received by the Stream Server and split by a `Demux` `[1, 4, 4, 1]` into the `QArm Mini` subsystem inputs.

| Index | Byte offset | Field | Units | Model block |
|---|---|---|---|---|
| 0 | 0 | Control mode | 0 = joint, 1 = end effector | Inport "Control Mode" |
| 1 | 8 | Joint 1 angle command | rad | Inport "Commanded Joint Angles (rad) [4]" |
| 2 | 16 | Joint 2 angle command | rad | same |
| 3 | 24 | Joint 3 angle command | rad | same |
| 4 | 32 | Joint 4 angle command | rad | same |
| 5 | 40 | End-effector position x | m | Inport "Commanded Position (m) [4]", inverse kinematics `p` |
| 6 | 48 | End-effector position y | m | same |
| 7 | 56 | End-effector position z | m | same |
| 8 | 64 | Wrist angle gamma | rad | inverse kinematics `gamma` |
| 9 | 72 | Gripper position command | 0 to 1 | Inport "Gripper Position (0-1)" |

Every packet carries both an arm command and a gripper command. In joint mode the end-effector fields are ignored, and in end-effector mode the joint fields are ignored.

## Model -> ROS packet (13 x float64, 104 bytes)

A `Mux` of the `QArm Mini` subsystem outputs feeds the Stream Server.

| Index | Byte offset | Field | Units | Model block |
|---|---|---|---|---|
| 0-3 | 0-24 | Joint 1-4 measured angle | rad | "Measured Position (rad, %) [5]" |
| 4 | 32 | Gripper measured position | as labelled in the model, % | "Measured Gripper Position (%)" |
| 5-7 | 40-56 | End-effector position x, y, z in the base frame {0} | m | "Measured EE Position (m) [3]", forward kinematics |
| 8-11 | 64-88 | Joint 1-4 measured speed | rad/s | "Meas Speeds (rad/s, %/s) [5]" |
| 12 | 96 | Gripper measured speed | as labelled in the model, %/s | "Measured Gripper Speed(%/s)" |

Joint and gripper currents are computed in the model but not sent. The gripper command is 0 to 1 while the gripper feedback is labelled in %; the node publishes the feedback value unchanged.

## Model command handling

These rules run inside the model on every step and decide what the arm actually does.

| Mode | Rule |
|---|---|
| 0 | If `sum(abs(joint command)) <= pi`, the command is replaced by the home pose `[0, pi/2, -pi/2, pi/2]`. |
| 0 | Otherwise the joint command is used as is. |
| 1 | If `norm([x y z gamma]) <= 0.2`, the command is replaced by the safe pose `[0.2, 0, 0.2, 0]`. |
| 1 | Inverse kinematics picks the solution nearest the measured joint angles. If there is no solution, the measured joint angles are commanded, so the arm holds its position. |
| other | All four joints are commanded to 0. |
| all | Joint commands are saturated to lower `[-pi/2, 0, -3pi/4, 0]` and upper `[5pi/4, pi, 0, 3pi/4]` rad. |

What this means for the node:

- The node only sends mode 0 or 1.
- With `reject_rt_substituted_commands: true` (default), the node rejects joint targets whose absolute values sum to pi or less, and end-effector targets with a norm of 0.2 or less, with a warning instead of sending them. Without this check the arm would move to the home or safe pose.
- The packet has no "passive" or "hold" mode. Every packet sent is a pose command.

## Model behaviour with no client

The Stream Server's default output is `zeros(10,1)`. Before any packet arrives, the model sees mode 0 with a zero joint command, whose absolute sum is 0, so it commands the home pose. **The arm moves to home as soon as the model starts, whether or not ROS is running.** This is why the launch file defaults to `start_rt:=false`.

When the node disconnects, the Stream Server may either keep its last received packet or return to its default output. In the second case the arm moves to home. Keep the arm clear of obstacles when stopping or restarting the node.

## Client implementation

`src/stream_interface.cpp` uses these Quanser SDK symbols:

| Symbol | Use |
|---|---|
| `t_pstream`, `t_pstream_options`, `t_pstream_state` | handle, options, state |
| `pstream_connect(uri, &options, &client)` | on configure; returns immediately, the link completes later |
| `pstream_receive(client, buffer)` | every loop; never blocks |
| `pstream_send(client, buffer)` | only while commands are enabled and fresh |
| `pstream_get_state(client, &state)` | link state |
| `pstream_close(client)` | on cleanup, shutdown, error, destruction |
| `PSTREAM_FLAG_LITTLE_ENDIAN`, `_MULTITHREADED`, `_MINIMIZE_LATENCY`, `_SEND_MOST_RECENT`, `_RECEIVE_MOST_RECENT` | option flags |
| `QERR_WOULD_BLOCK` | "no new data" / "not sent yet" |

Options: unit size `sizeof(t_double)`, 10 send units, 13 receive units, buffers 1460 bytes, FIFOs 1000, fixed dimensions, little endian to match the model's Stream Server.

Return codes: `pstream_receive` and `pstream_send` return a non-negative value on success, which the node treats as success. `-QERR_WOULD_BLOCK` means no data yet. Any other negative value is logged once; the persistent stream reconnects on its own and does not need to be closed and reopened.

## Timing

| Item | Value |
|---|---|
| Model step | 1/30 s |
| ROS loop | `loop_period_ms` (10 ms default): receive, then send if allowed |
| Feedback publish | each time `pstream_receive` returns new data |
| Command send | each loop while enabled and the latest command is younger than `command_timeout` |
| Feedback watchdog | commands are disabled automatically when feedback is older than `feedback_timeout` |
