# Copyright 2026 Bashar Mustafa Ali Mohammed Ahmed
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
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    """Create the configurable UAV-UGV mission controller launch description."""
    parameters = {
        'hover_altitude': LaunchConfiguration('hover_altitude'),
        'tracking_tolerance': LaunchConfiguration('tracking_tolerance'),
        'pose_timeout': LaunchConfiguration('pose_timeout'),
        'assist_altitude': LaunchConfiguration('assist_altitude'),
        'search_radius': LaunchConfiguration('search_radius'),
        'gazebo_origin_x': LaunchConfiguration('gazebo_origin_x'),
        'gazebo_origin_y': LaunchConfiguration('gazebo_origin_y'),
    }

    arguments = [
        DeclareLaunchArgument(
            'hover_altitude',
            default_value='5.0',
            description='UAV hover altitude in metres',
        ),
        DeclareLaunchArgument(
            'tracking_tolerance',
            default_value='2.0',
            description='Maximum desired horizontal UAV-UGV separation in metres',
        ),
        DeclareLaunchArgument(
            'pose_timeout',
            default_value='1.0',
            description='Maximum UGV pose age in seconds',
        ),
        DeclareLaunchArgument(
            'assist_altitude',
            default_value='1.5',
            description='UAV assistance altitude above the local origin in metres',
        ),
        DeclareLaunchArgument(
            'search_radius',
            default_value='2.0',
            description='Search pattern radius in metres',
        ),
        DeclareLaunchArgument(
            'gazebo_origin_x',
            default_value='0.0',
            description='Gazebo ENU origin X coordinate in metres',
        ),
        DeclareLaunchArgument(
            'gazebo_origin_y',
            default_value='0.0',
            description='Gazebo ENU origin Y coordinate in metres',
        ),
    ]

    controller = Node(
        package='uav_ugv_tracker',
        executable='mission_controller',
        name='mission_controller',
        output='screen',
        parameters=[parameters],
    )

    goal_detector = Node(
        package='uav_ugv_tracker',
        executable='ugv_goal_detector',
        name='ugv_goal_detector',
        output='screen',
        parameters=[{
            'goal_x': 3.0,
            'goal_y': 0.0,
            'goal_tolerance': 0.30,
        }],
    )

    return LaunchDescription(arguments + [controller, goal_detector])
