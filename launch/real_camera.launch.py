"""USB camera + Florence-2 + relative estimator + optional RViz2."""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    share = get_package_share_directory('pillar_camera_sim')
    config = lambda name: os.path.join(share, 'config', name)
    return LaunchDescription([
        DeclareLaunchArgument('camera_device', default_value='/dev/video0'),
        DeclareLaunchArgument('use_rviz', default_value='true'),
        DeclareLaunchArgument('initial_distance_m', default_value='0.0'),
        DeclareLaunchArgument('pillar_spacing_m', default_value='0.66'),
        DeclareLaunchArgument('auto_reference', default_value='true'),
        Node(package='pillar_camera_sim', executable='real_camera_node',
             name='real_camera_node', output='screen',
             parameters=[config('real_camera.yaml'),
                         {'device': ParameterValue(LaunchConfiguration('camera_device'), value_type=str)}]),
        Node(package='pillar_camera_sim', executable='florence2_detector',
             name='florence2_detector', output='screen',
             parameters=[config('florence2.yaml'),
                         {'focal_length_px': 0.0,
                          'pillar_spacing': ParameterValue(LaunchConfiguration('pillar_spacing_m'), value_type=float)}]),
        Node(package='pillar_camera_sim', executable='relative_estimator',
             name='relative_estimator', output='screen',
             parameters=[config('relative_estimator.yaml'),
                         {'initial_distance_m': ParameterValue(LaunchConfiguration('initial_distance_m'), value_type=float),
                          'pillar_spacing_m': ParameterValue(LaunchConfiguration('pillar_spacing_m'), value_type=float),
                          'auto_reference': ParameterValue(LaunchConfiguration('auto_reference'), value_type=bool)}]),
        Node(package='rviz2', executable='rviz2', name='rviz2',
             arguments=['-d', config('real_camera.rviz')], output='screen',
             condition=IfCondition(LaunchConfiguration('use_rviz'))),
    ])
