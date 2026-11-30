# Starts qarm_mini_hardware_interface and, only when asked, the RT model described in
# config/rt_model.yaml (or the file given by rt_config:=<path>). Also starts the colour CSI
# camera node qarm_mini_camera unless start_camera:=false; the camera does not use the RT model.
#
# Safety defaults:
#   start_rt:=false      The RT model is NOT started. Starting it can move the arm (see
#                        docs/stream_protocol.md, "RT behaviour with no client").
#   Commands disabled    Configuring and activating the node only opens the stream and
#                        publishes feedback. Nothing is sent to the arm until a client calls
#                        /qarm_mini_hardware_interface/enable_commands and then publishes commands.

import os
import subprocess

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, EmitEvent, ExecuteProcess, LogInfo,
                            OpaqueFunction, RegisterEventHandler, TimerAction)
from launch.event_handlers import OnProcessExit, OnProcessStart, OnShutdown
from launch.events import matches_action
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import LifecycleNode, Node
from launch_ros.event_handlers import OnStateTransition
from launch_ros.events.lifecycle import ChangeState
from lifecycle_msgs.msg import Transition

PACKAGE = 'qarm_mini_hardware'
RT_CONFIG_KEYS = ('name', 'executable', 'target_uri', 'model_args')


def _is_true(value):
    return str(value).lower() in ('1', 'true', 'yes', 'on')


def _load_rt_config(path):
    """Return the rt_model section of the RT config file, or raise ValueError."""
    with open(path, 'r') as f:
        data = yaml.safe_load(f) or {}
    rt = data.get('rt_model')
    if not isinstance(rt, dict):
        raise ValueError(f'"{path}" has no rt_model section')
    missing = [k for k in RT_CONFIG_KEYS if k not in rt]
    if missing:
        raise ValueError(f'"{path}" rt_model is missing: {", ".join(missing)}')
    if not isinstance(rt['model_args'], list):
        raise ValueError(f'"{path}" rt_model.model_args must be a list')
    return rt


def _launch_setup(context):
    share = get_package_share_directory(PACKAGE)
    params_file = LaunchConfiguration('params_file').perform(context)
    driver_uri = LaunchConfiguration('driver_uri').perform(context)
    namespace = LaunchConfiguration('namespace').perform(context)
    start_rt = _is_true(LaunchConfiguration('start_rt').perform(context))
    rt_config = LaunchConfiguration('rt_config').perform(context)
    rt_executable = LaunchConfiguration('rt_executable').perform(context)
    rt_target_uri = LaunchConfiguration('rt_target_uri').perform(context)
    auto_activate = _is_true(LaunchConfiguration('auto_activate').perform(context))
    configure_delay = float(LaunchConfiguration('configure_delay').perform(context))
    rt_settle_delay = float(LaunchConfiguration('rt_settle_delay').perform(context))

    if not params_file:
        params_file = os.path.join(share, 'config', 'hardware.yaml')

    params = [params_file]
    if driver_uri:
        params.append({'driver_uri': driver_uri})

    node = LifecycleNode(
        package=PACKAGE,
        executable='qarm_mini_hardware_interface',
        name='qarm_mini_hardware_interface',
        namespace=namespace,
        output='screen',
        parameters=params,
    )

    actions = []

    # Lifecycle: configure after a delay, then activate on reaching 'inactive'.
    # Activation does not enable actuator commands.
    if auto_activate:
        actions.append(RegisterEventHandler(OnProcessStart(
            target_action=node,
            on_start=[
                LogInfo(msg=f'Configuring qarm_mini_hardware_interface in {configure_delay} s...'),
                TimerAction(period=configure_delay, actions=[EmitEvent(event=ChangeState(
                    lifecycle_node_matcher=matches_action(node),
                    transition_id=Transition.TRANSITION_CONFIGURE))]),
            ])))
        actions.append(RegisterEventHandler(OnStateTransition(
            target_lifecycle_node=node,
            goal_state='inactive',
            entities=[
                LogInfo(msg='Configured. Activating (feedback only; commands stay disabled)...'),
                EmitEvent(event=ChangeState(
                    lifecycle_node_matcher=matches_action(node),
                    transition_id=Transition.TRANSITION_ACTIVATE)),
            ])))

    if not start_rt:
        actions.append(LogInfo(
            msg='start_rt is false: the RT model was NOT started. Start it yourself with '
                'quarc_run, or relaunch with start_rt:=true. The node will connect to '
                f'{driver_uri or "the driver_uri in the params file"}.'))
        actions.append(node)
        return actions

    # start_rt:=true. Read the RT model settings; launch arguments override the file.
    if not rt_config:
        rt_config = os.path.join(share, 'config', 'rt_model.yaml')
    try:
        rt = _load_rt_config(rt_config)
    except (OSError, ValueError, yaml.YAMLError) as e:
        return [LogInfo(msg=f'start_rt:=true but the RT config is unusable: {e}. '
                            'Nothing was started.')]

    rt_name = str(rt['name'])
    rt_model_args = [str(a) for a in rt['model_args']]
    if not rt_target_uri:
        rt_target_uri = str(rt['target_uri'])
    if not rt_executable:
        rt_executable = str(rt['executable'])
    if not os.path.isabs(rt_executable):
        rt_executable = os.path.join(share, 'rt', rt_executable)

    # The QUARC target (quarc_run -t, normally port 17000) is not the model's Stream
    # Server (driver_uri, port 18888). Mixing them up makes quarc_run fail with exit code 1.
    stream_uri = driver_uri
    if not stream_uri:
        try:
            with open(params_file, 'r') as f:
                stream_uri = (yaml.safe_load(f) or {}).get(
                    'qarm_mini_hardware_interface', {}).get(
                    'ros__parameters', {}).get('driver_uri', '')
        except (OSError, yaml.YAMLError, AttributeError):
            stream_uri = ''
    if stream_uri and rt_target_uri == stream_uri:
        return [LogInfo(msg=(
            f'start_rt:=true but the QUARC target URI "{rt_target_uri}" is the Stream Server '
            'URI (driver_uri). quarc_run needs the QUARC target, normally '
            'tcpip://localhost:17000. Fix rt_target_uri or rt_model.target_uri in '
            f'{rt_config}. Nothing was started.'))]

    # Refuse placeholders and missing files.
    if rt_executable.endswith('.placeholder') or not os.path.isfile(rt_executable):
        return [LogInfo(msg=(
            f'start_rt:=true but no real RT executable at "{rt_executable}". '
            f'Build the {rt_name} model with QUARC and set rt_model.executable in {rt_config} '
            'or pass rt_executable:=<path>. See rt/README.md. Nothing was started.'))]

    # QUARC identifies a loaded model by its executable file name, including the
    # .rt-<target> suffix (QUARC "Command Line Tools" docs).
    rt_model_file = os.path.basename(rt_executable)
    stop_cmd = ['quarc_run', '-q', '-Q', '-t', rt_target_uri, rt_model_file]

    def _stop_rt(_context):
        # Runs during shutdown too; -Q and capture_output keep a "not running" error quiet.
        subprocess.run(stop_cmd, capture_output=True)

    # quarc_run -r fails if a model with the same name is already loaded (for example
    # left over from an earlier session), so stop it first.
    try:
        subprocess.run(stop_cmd, capture_output=True, timeout=15)
    except FileNotFoundError:
        return [LogInfo(msg='start_rt:=true but quarc_run is not on PATH. Nothing was started.')]
    except subprocess.TimeoutExpired:
        pass

    # quarc_run -r downloads the model, loads it, then exits. Start the node only after
    # it exits with 0; starting on process start races the download on slow targets.
    rt_start = ExecuteProcess(
        cmd=['quarc_run', '-r', '-t', rt_target_uri, rt_executable] + rt_model_args,
        name=f'{rt_name}_start',
        output='screen',
    )

    def _on_rt_start_exit(event, _context):
        if event.returncode != 0:
            return [LogInfo(msg=(
                f'quarc_run -r failed with exit code {event.returncode} for {rt_executable} '
                f'on {rt_target_uri}. The hardware node was not started.'))]
        return [
            LogInfo(msg=f'RT model {rt_model_file} loaded. Starting the hardware node in '
                        f'{rt_settle_delay} s.'),
            TimerAction(period=rt_settle_delay, actions=[node]),
        ]

    actions += [
        LogInfo(msg='WARNING: start_rt:=true. The RT model drives the arm as soon as it starts.'),
        LogInfo(msg='Running: ' + ' '.join(['quarc_run', '-r', '-t', rt_target_uri,
                                            rt_executable] + rt_model_args)),
        RegisterEventHandler(OnProcessExit(target_action=rt_start, on_exit=_on_rt_start_exit)),
        RegisterEventHandler(OnProcessExit(
            target_action=node,
            on_exit=[
                OpaqueFunction(function=_stop_rt),
                LogInfo(msg='Hardware node exited; stopping the RT model.'),
            ])),
        # Also stop the model on Ctrl-C before the node has started.
        RegisterEventHandler(OnShutdown(on_shutdown=[OpaqueFunction(function=_stop_rt)])),
        rt_start,
    ]
    return actions


def _camera_setup(context):
    # The camera does not use the RT model, so it starts on its own, whatever start_rt does.
    if not _is_true(LaunchConfiguration('start_camera').perform(context)):
        return []
    camera_params = LaunchConfiguration('camera_params_file').perform(context)
    if not camera_params:
        camera_params = os.path.join(get_package_share_directory(PACKAGE), 'config', 'camera.yaml')
    return [Node(
        package=PACKAGE,
        executable='qarm_mini_camera',
        name='qarm_mini_camera',
        namespace=LaunchConfiguration('namespace').perform(context),
        output='screen',
        parameters=[camera_params],
    )]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('params_file', default_value='',
                              description='Parameter YAML. Empty uses config/hardware.yaml.'),
        DeclareLaunchArgument('driver_uri', default_value='',
                              description='Override driver_uri (Stream Server URI).'),
        DeclareLaunchArgument('namespace', default_value='',
                              description='Robot namespace for the node.'),
        DeclareLaunchArgument('start_rt', default_value='false',
                              description='Start the RT model with quarc_run. Default false.'),
        DeclareLaunchArgument('rt_config', default_value='',
                              description='RT model YAML. Empty uses config/rt_model.yaml.'),
        DeclareLaunchArgument('rt_executable', default_value='',
                              description='Override rt_model.executable from the RT config.'),
        DeclareLaunchArgument('rt_target_uri', default_value='',
                              description='Override rt_model.target_uri from the RT config.'),
        DeclareLaunchArgument('rt_settle_delay', default_value='2.0',
                              description='Seconds between quarc_run -r finishing and the '
                                          'hardware node starting (start_rt:=true only).'),
        DeclareLaunchArgument('auto_activate', default_value='true',
                              description='Configure and activate the node automatically. '
                                          'Activation does not enable commands.'),
        DeclareLaunchArgument('configure_delay', default_value='3.0',
                              description='Seconds to wait before configuring.'),
        DeclareLaunchArgument('start_camera', default_value='true',
                              description='Start the colour CSI camera node.'),
        DeclareLaunchArgument('camera_params_file', default_value='',
                              description='Camera parameter YAML. Empty uses config/camera.yaml.'),
        OpaqueFunction(function=_launch_setup),
        OpaqueFunction(function=_camera_setup),
    ])
