#!/usr/bin/env python3
"""
Launch: mpc_nav.launch.py
Starts path_smoother + mpc_controller + obstacle_visualizer.
Optionally starts dynamic_obstacle_spawner.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch.conditions import IfCondition
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():

    pkg = FindPackageShare('mpc_nav_proj')

    use_dynamic = DeclareLaunchArgument(
        'use_dynamic_obstacles', default_value='false',
        description='Spawn random dynamic obstacles')

    waypoints_file_arg = DeclareLaunchArgument(
        'waypoints_file',
        default_value=PathJoinSubstitution([pkg, 'waypoints', 'waypoints.yaml']),
        description='Path to waypoints YAML')

    path_smoother = Node(
        package='mpc_nav_proj',
        executable='path_smoother',
        name='path_smoother',
        output='screen',
        parameters=[{
            'waypoints_file': LaunchConfiguration('waypoints_file'),
            'resolution':     0.05,
        }],
    )

    mpc_controller = Node(
        package='mpc_nav_proj',
        executable='mpc_controller',
        name='mpc_controller',
        output='screen',
    )

    obstacle_viz = Node(
        package='mpc_nav_proj',
        executable='obstacle_avoidance',
        name='obstacle_visualizer',
        output='screen',
    )

    dynamic_spawner = Node(
        package='mpc_nav_proj',
        executable='dynamic_obstacle_spawner',
        name='dynamic_obstacle_spawner',
        output='screen',
        condition=IfCondition(LaunchConfiguration('use_dynamic_obstacles')),
        parameters=[{
            'spawn_interval': 8.0,
            'despawn_delay':  5.0,
            'spawn_dist':     1.2,
        }],
    )

    return LaunchDescription([
        use_dynamic,
        waypoints_file_arg,
        path_smoother,
        mpc_controller,
        obstacle_viz,
        dynamic_spawner,
    ])
