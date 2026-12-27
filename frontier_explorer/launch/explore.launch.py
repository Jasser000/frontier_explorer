# Copyright 2026 Jasser Zaag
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

"""Start frontier_explorer for any robot that already runs SLAM and Nav2."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    default_params = os.path.join(
        get_package_share_directory('frontier_explorer'), 'config', 'params.yaml')

    namespace = LaunchConfiguration('namespace')
    use_sim_time = LaunchConfiguration('use_sim_time')
    params_file = LaunchConfiguration('params_file')
    log_level = LaunchConfiguration('log_level')
    autostart = LaunchConfiguration('autostart')

    return LaunchDescription([
        DeclareLaunchArgument(
            'namespace', default_value='',
            description='Robot namespace, e.g. robot1 (empty for a single robot)'),
        DeclareLaunchArgument(
            'use_sim_time', default_value='false',
            description='Use /clock from the simulator'),
        DeclareLaunchArgument(
            'params_file', default_value=default_params,
            description='Full path to the parameter file'),
        DeclareLaunchArgument(
            'log_level', default_value='info',
            description='debug, info, warn, error'),
        DeclareLaunchArgument(
            'autostart', default_value='true',
            description='Configure and activate frontier_explorer automatically'),

        Node(
            package='frontier_explorer',
            executable='explorer_node',
            name='frontier_explorer',
            namespace=namespace,
            output='screen',
            parameters=[params_file, {'use_sim_time': use_sim_time}],
            # Nav2 convention: in a namespace, TF lives on <ns>/tf, not on /tf.
            remappings=[('/tf', 'tf'), ('/tf_static', 'tf_static')],
            arguments=['--ros-args', '--log-level', log_level],
        ),

        # Drives the lifecycle transitions configure -> activate, like Nav2.
        Node(
            package='nav2_lifecycle_manager',
            executable='lifecycle_manager',
            name='lifecycle_manager_exploration',
            namespace=namespace,
            output='screen',
            parameters=[{
                'use_sim_time': use_sim_time,
                'autostart': autostart,
                'node_names': ['frontier_explorer'],
                # frontier_explorer does not implement Nav2's bond heartbeat.
                'bond_timeout': 0.0,
            }],
        ),
    ])
