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

"""Gazebo + SLAM + Nav2 (from nav2_bringup) + frontier_explorer, for tb3 or tb4."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, GroupAction, IncludeLaunchDescription,
                            TimerAction)
from launch.conditions import LaunchConfigurationEquals
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    nav2_launch_dir = os.path.join(get_package_share_directory('nav2_bringup'), 'launch')
    explore_launch = os.path.join(
        get_package_share_directory('frontier_explorer'), 'launch', 'explore.launch.py')

    headless = LaunchConfiguration('headless')
    use_rviz = LaunchConfiguration('use_rviz')
    rviz_config_file = LaunchConfiguration('rviz_config_file')

    def simulation(robot):
        return IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(nav2_launch_dir, f'{robot}_simulation_launch.py')),
            launch_arguments={
                'slam': 'True',
                'headless': headless,
                'use_rviz': use_rviz,
                'rviz_config_file': rviz_config_file,
            }.items(),
            condition=LaunchConfigurationEquals('robot', robot),
        )

    explorer = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(explore_launch),
        launch_arguments={
            'use_sim_time': 'true',
            'params_file': LaunchConfiguration('explorer_params_file'),
        }.items(),
    )

    return LaunchDescription([
        DeclareLaunchArgument('robot', default_value='tb3', description='tb3 or tb4'),
        DeclareLaunchArgument('headless', default_value='False', description='Hide Gazebo'),
        DeclareLaunchArgument('use_rviz', default_value='True', description='Start RViz'),
        DeclareLaunchArgument(
            'rviz_config_file',
            default_value=os.path.join(
                get_package_share_directory('frontier_explorer_demos'), 'rviz', 'explore.rviz'),
            description='RViz view: map, frontiers, plan, laser scan and robot'),
        # Not called 'params_file': launch arguments are visible to every included
        # launch file, and nav2_bringup would load our file instead of its own.
        DeclareLaunchArgument(
            'explorer_params_file',
            default_value=os.path.join(
                get_package_share_directory('frontier_explorer'), 'config', 'params.yaml'),
            description='frontier_explorer parameter file'),
        simulation('tb3'),
        simulation('tb4'),
        # Give Gazebo, SLAM and Nav2 time to come up; the explorer would wait anyway.
        # GroupAction scopes the include, so its launch arguments do not leak.
        TimerAction(period=10.0, actions=[GroupAction([explorer])]),
    ])
