# Copyright 2026 KUKA Hungaria Kft.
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

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def launch_rviz(context):
    config = LaunchConfiguration("rviz_config").perform(context)
    if not config.strip():
        rviz_file = (
            "view_6_axis_kl_urdf.rviz"
            if LaunchConfiguration("use_external_axis").perform(context).lower() == "true"
            else "view_6_axis_urdf.rviz"
        )
        config = os.path.join(get_package_share_directory("kuka_resources"), "config", rviz_file)

    return [
        Node(
            package="rviz2",
            executable="rviz2",
            name="rviz2",
            output="log",
            arguments=["-d", config, "--ros-args", "--log-level", "error"],
        )
    ]


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument("rviz_config", default_value=""),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(os.path.dirname(__file__), "startup.launch.py")
                )
            ),
            OpaqueFunction(function=launch_rviz),
        ]
    )
