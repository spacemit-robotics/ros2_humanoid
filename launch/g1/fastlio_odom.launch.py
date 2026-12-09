"""Convert Fast LIO2 odometry to planar odometry and TF."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'use_sim_time', default_value='false',
            description='Use /clock during bag playback.'),
        DeclareLaunchArgument(
            'flip_yz', default_value='true',
            description='Convert G1 LIO FRD world/body axes to ROS FLU before planar projection.'),
        DeclareLaunchArgument(
            'tf_stamp_source',
            default_value='odometry',
            choices=['now', 'odometry'],
            description='Odometry and TF timestamp: input measurement or publication time.',
        ),
        Node(
            package='humanoid',
            executable='fastlio_odom_converter_node',
            name='fastlio_odom_converter_node',
            parameters=[{
                'use_sim_time': ParameterValue(
                    LaunchConfiguration('use_sim_time'), value_type=bool),
                'input_topic': '/Odometry',
                'output_topic': '/odom',
                'odom_frame': 'odom',
                'base_frame': 'base_footprint',
                'fixed_z': 0.0,
                'publish_tf': True,
                'flip_yz': ParameterValue(LaunchConfiguration('flip_yz'), value_type=bool),
                'tf_stamp_source': LaunchConfiguration('tf_stamp_source'),
                # Larger gaps or backward time reset the velocity estimate.
                'max_dt': 1.0,
                # x, y, z, roll, pitch, yaw; tune for the input data and sampling rate.
                'twist_covariance_diagonal': [0.1, 0.1, 1e6, 1e6, 1e6, 0.1],
            }],
            output='screen',
        ),
    ])
