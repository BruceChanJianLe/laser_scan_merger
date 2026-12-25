# Copyright 2025 Bruce Chan Jian Le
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
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import ComposableNodeContainer
from launch_ros.descriptions import ComposableNode

ARGUMENTS = [
    DeclareLaunchArgument(
        'robotname',
        default_value='example',
        description='Pass robotname to select configuration for merger',
    ),
    DeclareLaunchArgument(
        'params_file',
        default_value=PathJoinSubstitution([
            get_package_share_directory('laser_scan_merger'),
            'config',
            LaunchConfiguration('robotname'),
            'param.yaml'
        ]),
        description='Parameter file for the merger, defaults to the '
                    'installed config/<robotname>/param.yaml',
    ),
]


def generate_launch_description():
    container = ComposableNodeContainer(
        package='rclcpp_components',
        executable='component_container',
        name='component_manager_node',
        namespace='',
        composable_node_descriptions=[
            ComposableNode(
                package='laser_scan_merger',
                plugin='util::LaserScanMerger',
                name='laser_scan_merger_node',
                parameters=[LaunchConfiguration('params_file')]
            )
        ],
        output='screen'
    )

    ld = LaunchDescription(ARGUMENTS)
    ld.add_action(container)

    return ld
