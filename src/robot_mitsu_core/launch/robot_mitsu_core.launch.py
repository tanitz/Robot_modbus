"""robot_mitsu_core.launch.py - the new control system (ARCHITECTURE 3).

Starts:
  * static TF of the SRDF virtual joint            (robot_mitsu_moveit_config)
  * robot_state_publisher                          (robot_mitsu_moveit_config/rsp.launch.py)
  * move_group - PLANNING SERVICES ONLY            (robot_mitsu_moveit_config/move_group.launch.py)
  * robot_mitsu_core - the core; it is the ONLY publisher of /joint_states
  * robot_mitsu_plcsim                             (only with sim:=true)
  * RViz                                           (only with use_rviz:=true)

NOT started on purpose: ros2_control_node, controllers, joint_state_broadcaster.
Nothing published on a ROS topic can move the robot (ARCHITECTURE 2.4).

ROS traffic stays on this machine: ROS_LOCALHOST_ONLY=1 is set for every node
started here (argument ros_localhost_only, default true). Without it any host
in the same ROS_DOMAIN_ID on the LAN could publish /joint_states or /tf, or
answer the planning services, and so influence a motion the operator starts -
none of which passes through the core's HTTP authentication. Set it to false
only for debugging from another machine (e.g. RViz on a laptop), never in
production.

ROS_DOMAIN_ID: every node started here runs in the domain of the argument
ros_domain_id (default 42), whatever the calling shell has set - so the new
system never shares a DDS domain with the old one (robot_mitsu.launch.py, the
PyQt GUI: domain 0 unless the shell says otherwise), whose /joint_states and
/tf would otherwise mix with ours. To look at the topics from a terminal:
  ROS_DOMAIN_ID=42 ROS_LOCALHOST_ONLY=1 ros2 topic list

Arguments:
  sim       (default false)  true: start the PLC simulator on 127.0.0.1:<sim_port>
                             and run the core with --sim (it connects to it).
                             false: the core runs with --no-sim (REAL mode), also
                             when the config file says sim.enabled = true - this
                             argument alone decides between SIM and REAL.
  use_rviz  (default false)  true: also start RViz with the MoveIt display (debugging).
  config    (default "")     path of the core config file (JSON); "" = built-in defaults.
  sim_port  (default 1502)   port of the simulator.
  ros_localhost_only (default true)  restrict DDS to the loopback interface (see above).
  ros_domain_id (default 42)  ROS_DOMAIN_ID of every node started here (0..101).

Examples:
  ros2 launch robot_mitsu_core robot_mitsu_core.launch.py sim:=true
  ros2 launch robot_mitsu_core robot_mitsu_core.launch.py config:=/home/it/Robot_mitsu/core.json
Then open the UI:  ros2 run robot_mitsu_core robot_mitsu_ui
"""

import os

from ament_index_python.packages import get_package_prefix
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, OpaqueFunction,
                            SetEnvironmentVariable)
from launch.conditions import IfCondition
from launch.substitutions import PythonExpression
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder


def _check_args(context, *args, **kwargs):
    """Runs BEFORE any node is started: a wrong argument must end the launch
    with nothing running (a failure in _core_and_sim, which runs last, used to
    leave robot_state_publisher behind as an orphan)."""
    config = LaunchConfiguration('config').perform(context).strip()
    sim_port = LaunchConfiguration('sim_port').perform(context).strip()
    if not sim_port.isdigit() or not 1 <= int(sim_port) <= 65535:
        raise RuntimeError(f'sim_port must be a TCP port 1..65535, not {sim_port!r}')
    if config and not os.path.isfile(os.path.expanduser(config)):
        raise RuntimeError(
            f'config file {config!r} does not exist - create it first, e.g. '
            'mkdir -p ~/.config/robot_mitsu_core && cp '
            '<share>/robot_mitsu_core/config/core.example.json ~/.config/robot_mitsu_core/core.json')
    return []


def _core_and_sim(context, *args, **kwargs):
    sim = LaunchConfiguration('sim').perform(context).strip().lower() in ('1', 'true', 'yes', 'on')
    config = LaunchConfiguration('config').perform(context).strip()
    sim_port = LaunchConfiguration('sim_port').perform(context).strip()
    if not sim_port.isdigit() or not 1 <= int(sim_port) <= 65535:
        raise RuntimeError(f'sim_port must be a TCP port 1..65535, not {sim_port!r}')
    if config and not os.path.isfile(os.path.expanduser(config)):
        raise RuntimeError(f'config file {config!r} does not exist')
    if config:
        config = os.path.expanduser(config)

    core_args = []
    if config:
        core_args += ['--config', config]
    actions = []
    if not sim:
        # The launch argument decides: without this a config file with
        # sim.enabled = true would put the core in SIM mode against a
        # simulator that nobody started (DEP-10).
        core_args += ['--no-sim']
    if sim:
        core_args += ['--sim', '--sim-port', sim_port]
        # NOT a launch_ros Node: the simulator is no ROS node, and Node would
        # append --ros-args, which its command line refuses.
        plcsim = os.path.join(get_package_prefix('robot_mitsu_plcsim'), 'lib', 'robot_mitsu_plcsim',
                              'robot_mitsu_plcsim')
        actions.append(ExecuteProcess(
            cmd=[plcsim, '--bind', '127.0.0.1', '--port', sim_port, '--no-stdin', '--quiet'],
            name='robot_mitsu_plcsim',
            output='screen',
        ))
    actions.append(Node(
        package='robot_mitsu_core',
        executable='robot_mitsu_core',
        name='robot_mitsu_core',
        output='screen',
        arguments=core_args,
        # SIGINT first: the core sends a safe stop and closes the PLC link.
        sigterm_timeout='8',
        sigkill_timeout='8',
    ))
    return actions


def _domain_id(context, *args, **kwargs):
    value = LaunchConfiguration('ros_domain_id').perform(context).strip()
    if not value.isdigit() or not 0 <= int(value) <= 101:
        raise RuntimeError(f'ros_domain_id must be a whole number 0..101, not {value!r}')
    return [SetEnvironmentVariable('ROS_DOMAIN_ID', str(int(value)))]


def generate_launch_description():
    moveit_config = MoveItConfigsBuilder(
        'robot_mitsu_szgh_2', package_name='robot_mitsu_moveit_config'
    ).to_moveit_configs()
    moveit_launch = moveit_config.package_path / 'launch'

    def include(name, condition=None, launch_arguments=None):
        return IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(moveit_launch / name)),
            condition=condition,
            launch_arguments=(launch_arguments or {}).items(),
        )

    return LaunchDescription([
        DeclareLaunchArgument('ros_localhost_only', default_value='true',
                              description='keep ROS (DDS) traffic on this machine; false only for remote debugging'),
        # FIRST action: every node started below inherits it.
        SetEnvironmentVariable('ROS_LOCALHOST_ONLY', PythonExpression([
            "'1' if '", LaunchConfiguration('ros_localhost_only'), "'.strip().lower() in ('1', 'true', 'yes', 'on') else '0'"])),
        DeclareLaunchArgument('ros_domain_id', default_value='42',
                              description='ROS_DOMAIN_ID of the new system (never the domain of the old one)'),
        # also before every node: overrides ROS_DOMAIN_ID of the calling shell
        OpaqueFunction(function=_domain_id),
        DeclareLaunchArgument('sim', default_value='false',
                              description='start robot_mitsu_plcsim and run the core against it (false: --no-sim)'),
        DeclareLaunchArgument('use_rviz', default_value='false',
                              description='also start RViz (debugging only)'),
        DeclareLaunchArgument('config', default_value='',
                              description='core config file (JSON); empty = built-in defaults'),
        DeclareLaunchArgument('sim_port', default_value='1502',
                              description='TCP port of the PLC simulator'),
        # argument checks BEFORE any node: a wrong argument ends the launch with nothing running
        OpaqueFunction(function=_check_args),

        include('static_virtual_joint_tfs.launch.py'),
        # TF at the rate the core publishes /joint_states (default of rsp.launch.py: 15 Hz)
        include('rsp.launch.py', launch_arguments={'publish_frequency': '50.0'}),
        # planning services only: no trajectory execution, no controller manager
        # (ARCHITECTURE 2.4; this also answers OPEN_ISSUES C3)
        include('move_group.launch.py', launch_arguments={'allow_trajectory_execution': 'false'}),
        include('moveit_rviz.launch.py', IfCondition(LaunchConfiguration('use_rviz'))),

        OpaqueFunction(function=_core_and_sim),
    ])
