# QUARC model

This folder holds the QUARC model that drives the QArm Mini, as a built executable and as its Simulink source:

| Item | Value |
|---|---|
| Executable | `qarm_mini_driver.rt-linux_qbot_platform` |
| Model source | `qarm_mini_driver.slx`, MATLAB R2025b with QUARC |
| QUARC target | `quarc_linux_qbot_platform.tlc` (QBot Platform computer, 64-bit ARM Linux) |
| Fixed step | 1/30 s |
| Stream Server URI | `tcpip://localhost:18888` (the node's `driver_uri`) |

`config/rt_model.yaml` points the launch file at the executable. The `.slx` is not needed to run the model; it is included so you can inspect or change it.

## Starting and stopping the model

The model drives the arm as soon as it starts: with no client connected it commands the home pose `[0, pi/2, -pi/2, pi/2]`. Make sure the arm is clear of obstacles before starting it. See [../docs/stream_protocol.md](../docs/stream_protocol.md#model-behaviour-with-no-client).

With the launch file (it starts the model, then the node, and stops the model on exit):

```bash
ros2 launch qarm_mini_hardware hardware.launch.py start_rt:=true
```

By hand, on the QBot Platform computer (`quarc_target_manager` must be running):

```bash
cd $(ros2 pkg prefix qarm_mini_hardware)/share/qarm_mini_hardware/rt
quarc_run -r -t tcpip://localhost:17000 qarm_mini_driver.rt-linux_qbot_platform -d %d -uri tcpip://%m:17001
quarc_run -q -t tcpip://localhost:17000 qarm_mini_driver.rt-linux_qbot_platform   # stop
```

`tcpip://localhost:17000` is the QUARC target, not the model's Stream Server (`tcpip://localhost:18888`). The launch file refuses to start the model if the two are the same.

## Using a rebuilt model

To change the model, open `qarm_mini_driver.slx` in MATLAB R2025b (or later) with QUARC and build it (QUARC > Build, target `quarc_linux_qbot_platform.tlc`). Then either copy the new executable into this folder before `colcon build`, or pass its path at launch:

```bash
ros2 launch qarm_mini_hardware hardware.launch.py start_rt:=true rt_executable:=/path/to/qarm_mini_driver.rt-linux_qbot_platform
```

Keep the Stream Server packet layout described in [../docs/stream_protocol.md](../docs/stream_protocol.md), or update `include/qarm_mini_hardware/stream_protocol.hpp` to match.

To run the model on another computer, change the Stream Server URI in the model so it listens on a reachable interface, and set the node's `driver_uri` to that host's address.
