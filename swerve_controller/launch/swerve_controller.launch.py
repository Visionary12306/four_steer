# Copyright 2026 visionaryhs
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

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    default_config = PathJoinSubstitution(
        [FindPackageShare("swerve_controller"), "config", "swerve_controller.yaml"]
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument("config", default_value=default_config),
            DeclareLaunchArgument("hardware_enabled", default_value="false"),
            DeclareLaunchArgument("simulation_mode", default_value="true"),
            DeclareLaunchArgument("calibration_mode", default_value="false"),
            Node(
                package="swerve_controller",
                executable="swerve_controller_node",
                name="swerve_controller",
                output="screen",
                parameters=[
                    LaunchConfiguration("config"),
                    {
                        "hardware_enabled": ParameterValue(
                            LaunchConfiguration("hardware_enabled"), value_type=bool
                        ),
                        "simulation_mode": ParameterValue(
                            LaunchConfiguration("simulation_mode"), value_type=bool
                        ),
                        "calibration_mode": ParameterValue(
                            LaunchConfiguration("calibration_mode"), value_type=bool
                        ),
                    },
                ],
            ),
        ]
    )
