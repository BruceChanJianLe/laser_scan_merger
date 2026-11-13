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

from os import path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import ComposableNodeContainer, Node
from launch_ros.descriptions import ComposableNode

ARGUMENTS = [
    DeclareLaunchArgument(
        'robotname',
        default_value='example',
        description='Pass robotname to select configuration for merger',
    ),
    DeclareLaunchArgument(
        'bag',
        description='Path to the demo rosbag, e.g. '
                    '<laser_scan_merger source>/test/demo_scan_rosbag/demo_scan',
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
                parameters=[PathJoinSubstitution([
                    get_package_share_directory('laser_scan_merger'),
                    'config',
                    LaunchConfiguration('robotname'),
                    'param.yaml'
                ])]
            )
        ],
        output='screen'
    )

    start_rviz2 = Node(
        package='rviz2',
        executable='rviz2',
        output='screen',
        arguments=[
            '-d', path.join(get_package_share_directory('laser_scan_merger'),
                            'rviz', 'demo.rviz')
        ],
    )

    play_rosbag = ExecuteProcess(
        cmd=['ros2', 'bag', 'play', '-l', LaunchConfiguration('bag')],
        output='screen'
    )

    ld = LaunchDescription(ARGUMENTS)
    ld.add_action(container)
    ld.add_action(start_rviz2)
    ld.add_action(play_rosbag)

    return ld
