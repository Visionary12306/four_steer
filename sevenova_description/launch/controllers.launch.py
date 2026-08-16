# Copyright 2026 VisionaryHS
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
)
from launch.conditions import UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import PathJoinSubstitution
from launch.substitutions.launch_configuration import LaunchConfiguration
from launch_ros.actions import Node


PASSTHROUGH_ARGUMENTS = (
    "use_sim_time",
    "use_fake_hardware",
    "fake_sensor_commands",
    "allow_ethercat_motion",
    "calibration_verified",
    "maximum_torque_per_mille",
    "brake_release_delay_ms",
    "brake_engage_delay_ms",
    "use_lidar",
)

ARGUMENTS = [
    DeclareLaunchArgument(
        "use_sim_time", default_value="false", choices=["true", "false"]
    ),
    DeclareLaunchArgument(
        "use_fake_hardware", default_value="true", choices=["true", "false"]
    ),
    DeclareLaunchArgument("fake_sensor_commands", default_value="false"),
    DeclareLaunchArgument(
        "allow_ethercat_motion", default_value="false", choices=["true", "false"]
    ),
    DeclareLaunchArgument(
        "calibration_verified", default_value="false", choices=["true", "false"]
    ),
    DeclareLaunchArgument("maximum_torque_per_mille", default_value="0"),
    DeclareLaunchArgument("brake_release_delay_ms", default_value="0"),
    DeclareLaunchArgument("brake_engage_delay_ms", default_value="0"),
    DeclareLaunchArgument(
        "use_lidar", default_value="true", choices=["true", "false"]
    ),
]


def generate_launch_description():
    package_share = get_package_share_directory("sevenova_description")
    manager_launch = PathJoinSubstitution(
        [package_share, "launch", "controller_manager.launch.py"]
    )
    manager = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([manager_launch]),
        launch_arguments=[
            (name, LaunchConfiguration(name)) for name in PASSTHROUGH_ARGUMENTS
        ],
        condition=UnlessCondition(LaunchConfiguration("use_sim_time")),
    )

    controllers = Node(
        package="controller_manager",
        executable="spawner",
        arguments=[
            "joint_state_broadcaster",
            "drive_module_steering_angle_controller",
            "drive_module_velocity_controller",
            "--controller-manager-timeout",
            "30",
        ],
        output="screen",
    )

    return LaunchDescription(ARGUMENTS + [manager, controllers])
