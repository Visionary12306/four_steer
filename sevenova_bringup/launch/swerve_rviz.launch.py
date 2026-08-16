from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node


ARGUMENTS = [
    DeclareLaunchArgument(
        "use_sim_time",
        default_value="false",
        choices=["true", "false"],
        description="Use simulation clock.",
    ),
    DeclareLaunchArgument(
        "use_fake_hardware",
        default_value="true",
        choices=["true", "false"],
        description="Use GenericSystem instead of the real EtherCAT hardware plugin.",
    ),
    DeclareLaunchArgument(
        "allow_ethercat_motion",
        default_value="false",
        choices=["true", "false"],
        description="Arm real EtherCAT motion after all commissioning interlocks pass.",
    ),
    DeclareLaunchArgument(
        "calibration_verified",
        default_value="false",
        choices=["true", "false"],
        description="Confirm all eight directions and zero offsets were verified.",
    ),
    DeclareLaunchArgument("maximum_torque_per_mille", default_value="0"),
    DeclareLaunchArgument("brake_release_delay_ms", default_value="0"),
    DeclareLaunchArgument("brake_engage_delay_ms", default_value="0"),
    DeclareLaunchArgument(
        "use_lidar",
        default_value="false",
        choices=["true", "false"],
        description="Add the lidar sensor to the robot description.",
    ),
    DeclareLaunchArgument(
        "rviz",
        default_value="true",
        choices=["true", "false"],
        description="Start RViz.",
    ),
    DeclareLaunchArgument(
        "teleop",
        default_value="false",
        choices=["true", "false"],
        description="Start the WASD/QE keyboard teleop node. Prefer running it in a separate interactive terminal.",
    ),
]


def generate_launch_description():
    pkg_description = get_package_share_directory("sevenova_description")
    pkg_swerve = get_package_share_directory("sevenova_swerve_controller")
    pkg_viz = get_package_share_directory("sevenova_viz")

    robot_description_launch = PathJoinSubstitution(
        [pkg_description, "launch", "robot_description.launch.py"]
    )
    swerve_controller_launch = PathJoinSubstitution(
        [pkg_swerve, "launch", "swerve_controller.launch.py"]
    )
    rviz_config = PathJoinSubstitution([pkg_viz, "rviz", "swerve.rviz"])

    robot_description = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([robot_description_launch]),
        launch_arguments=[
            ("use_sim_time", LaunchConfiguration("use_sim_time")),
            ("use_fake_hardware", LaunchConfiguration("use_fake_hardware")),
            ("allow_ethercat_motion", LaunchConfiguration("allow_ethercat_motion")),
            ("calibration_verified", LaunchConfiguration("calibration_verified")),
            ("maximum_torque_per_mille", LaunchConfiguration("maximum_torque_per_mille")),
            ("brake_release_delay_ms", LaunchConfiguration("brake_release_delay_ms")),
            ("brake_engage_delay_ms", LaunchConfiguration("brake_engage_delay_ms")),
            ("fake_sensor_commands", "false"),
            ("use_lidar", LaunchConfiguration("use_lidar")),
        ],
    )

    swerve_controller = TimerAction(
        period=2.0,
        actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource([swerve_controller_launch]),
                launch_arguments=[
                    ("use_sim_time", LaunchConfiguration("use_sim_time")),
                ],
            )
        ],
    )

    keyboard_teleop = TimerAction(
        period=3.0,
        actions=[
            Node(
                package="sevenova_bringup",
                executable="keyboard_teleop",
                name="keyboard_teleop",
                output="screen",
                emulate_tty=True,
                condition=IfCondition(LaunchConfiguration("teleop")),
            )
        ],
    )

    rviz = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        arguments=["-d", rviz_config],
        parameters=[{"use_sim_time": LaunchConfiguration("use_sim_time")}],
        output="screen",
        condition=IfCondition(LaunchConfiguration("rviz")),
    )

    ld = LaunchDescription(ARGUMENTS)
    ld.add_action(robot_description)
    ld.add_action(swerve_controller)
    ld.add_action(keyboard_teleop)
    ld.add_action(rviz)
    return ld
