# Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
# SPDX-License-Identifier: Apache-2.0
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import EqualsSubstitution, IfElseSubstitution, LaunchConfiguration
from launch_ros.actions import Node
from nav2_common.launch import RewrittenYaml


def generate_launch_description():
    package = get_package_share_directory('humanoid')
    navigation = os.path.join(get_package_share_directory('nav2_bringup'), 'launch',
                              'navigation_launch.py')
    profile = IfElseSubstitution(
        EqualsSubstitution(LaunchConfiguration('controller'), 'omni'),
        if_value=os.path.join(package, 'config', 'g1_rgbd_nav2_omni.yaml'),
        else_value=os.path.join(package, 'config', 'g1_rgbd_nav2_params.yaml'))
    params = LaunchConfiguration('params')
    # During incremental SLAM the global planner must not shortcut through unmapped cells.
    mapping_params = RewrittenYaml(
        source_file=params,
        param_rewrites={'planner_server.ros__parameters.GridBased.allow_unknown': 'false'},
        convert_types=True)
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('mapping', default_value='false'),
        DeclareLaunchArgument('controller', default_value='rpp', choices=['rpp', 'omni'],
                              description='G1 regulated pure pursuit or omnidirectional profile'),
        DeclareLaunchArgument('params', default_value=profile,
                              description='Explicit Nav2 YAML overrides the selected profile'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(navigation), launch_arguments={
                'use_sim_time': LaunchConfiguration('use_sim_time'),
                'params_file': IfElseSubstitution(
                    LaunchConfiguration('mapping'), if_value=mapping_params, else_value=params),
                'autostart': 'false', 'use_composition': 'False',
            }.items(),
        ),
        # Wait for TF and lifecycle service responses before the first transition.
        Node(package='humanoid', executable='g1_nav2_startup.py', output='screen'),
    ])
