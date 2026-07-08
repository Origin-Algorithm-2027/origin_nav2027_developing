# Copyright 2025 Lihan Chen
# Copyright 2024 Hongbiao Zhu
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
#
# Original work based on sensor_scan_generation package by Hongbiao Zhu.

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    params_file = os.path.join(
        get_package_share_directory("terrain_analysis"),
        "config",
        "terrain_analysis.yaml",
    )

    start_terrain_analysis_cmd = Node(
        package="terrain_analysis",
        executable="terrain_analysis_node",
        name="terrain_analysis",
        output="screen",
        namespace="",
        remappings=[("/tf", "tf"), ("/tf_static", "tf_static")],
        parameters=[params_file],
    )

    ld = LaunchDescription()

    # Add the actions
    ld.add_action(start_terrain_analysis_cmd)

    return ld
