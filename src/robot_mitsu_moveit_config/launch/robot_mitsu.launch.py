"""robot_mitsu.launch.py — demo.launch.py with real-robot /joint_states.

Same node set as demo.launch.py (generate_demo_launch inlined) with ONE
change: the ros2_control node loads ros2_controllers_real.yaml, whose
joint_state_broadcaster has use_local_topics: true. The mock hardware's
state therefore goes to /joint_state_broadcaster/joint_states and NOBODY
here publishes /joint_states.

/joint_states is owned by the GUI mux (gui/gui_main.py v1.5):
  * PLC not connected  -> passthrough of the mock stream (works like demo)
  * PLC connected      -> the servo's actual position read over Modbus
so RViz display, TF/FK (tool tip pose), IK seeds and planning start states
all follow the REAL robot - the mock controller keeps executing trajectories
internally (plan capture for the CT block still works) but no longer drives
the displayed state, which is what made the sim "run ahead and finish" while
the robot was still moving.

Run:
    ros2 launch robot_mitsu_moveit_config robot_mitsu.launch.py
    python3 gui/gui_main.py        (RViz has no /joint_states until the GUI runs)
"""

from moveit_configs_utils import MoveItConfigsBuilder
from moveit_configs_utils.launch_utils import DeclareBooleanLaunchArg
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    moveit_config = MoveItConfigsBuilder(
        "robot_mitsu_szgh_2", package_name="robot_mitsu_moveit_config"
    ).to_moveit_configs()
    launch_package_path = moveit_config.package_path

    ld = LaunchDescription()
    ld.add_action(
        DeclareBooleanLaunchArg(
            "db",
            default_value=False,
            description="By default, we do not start a database (it can be large)",
        )
    )
    ld.add_action(
        DeclareBooleanLaunchArg(
            "debug",
            default_value=False,
            description="By default, we are not in debug mode",
        )
    )
    ld.add_action(DeclareBooleanLaunchArg("use_rviz", default_value=True))

    ld.add_action(
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                str(launch_package_path / "launch/static_virtual_joint_tfs.launch.py")
            ),
        )
    )

    # robot_state_publisher: subscribes /joint_states (the GUI mux) -> TF
    ld.add_action(
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                str(launch_package_path / "launch/rsp.launch.py")
            ),
        )
    )

    ld.add_action(
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                str(launch_package_path / "launch/move_group.launch.py")
            ),
        )
    )

    ld.add_action(
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                str(launch_package_path / "launch/moveit_rviz.launch.py")
            ),
            condition=IfCondition(LaunchConfiguration("use_rviz")),
        )
    )

    ld.add_action(
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                str(launch_package_path / "launch/warehouse_db.launch.py")
            ),
            condition=IfCondition(LaunchConfiguration("db")),
        )
    )

    # Fake joint driver - the ONLY line that differs from demo.launch.py:
    # ros2_controllers_real.yaml moves the mock joint_state_broadcaster to
    # /joint_state_broadcaster/joint_states (use_local_topics), freeing
    # /joint_states for the GUI's real-robot mux.
    ld.add_action(
        Node(
            package="controller_manager",
            executable="ros2_control_node",
            parameters=[
                moveit_config.robot_description,
                str(moveit_config.package_path / "config/ros2_controllers_real.yaml"),
            ],
        )
    )

    ld.add_action(
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                str(launch_package_path / "launch/spawn_controllers.launch.py")
            ),
        )
    )

    return ld
