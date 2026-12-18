"""Cartographer з конфігурацією курсового проєкту (копія ardupilot_cartographer
з власним .lua, див. config/cartographer/fpv_cartographer.lua)."""
import os
from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    config_dir = os.path.join(FindPackageShare('fpv_course').find('fpv_course'),
                              'config', 'cartographer')
    rviz_config = str(Path(FindPackageShare('ardupilot_cartographer').find('ardupilot_cartographer'),
                           'rviz', 'cartographer.rviz'))

    # sdformat_urdf шукає моделі через SDF_PATH (як в оригінальному launch-файлі)
    if 'GZ_SIM_RESOURCE_PATH' in os.environ:
        gz = os.environ['GZ_SIM_RESOURCE_PATH']
        os.environ['SDF_PATH'] = (os.environ['SDF_PATH'] + ':' + gz) if 'SDF_PATH' in os.environ else gz

    use_sim_time = LaunchConfiguration('use_sim_time')
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('rviz', default_value='true'),
        Node(package='cartographer_ros', executable='cartographer_node', output='screen',
             parameters=[{'use_sim_time': use_sim_time}],
             arguments=['-configuration_directory', config_dir,
                        '-configuration_basename', 'fpv_cartographer.lua'],
             remappings=[('/imu', '/imu'), ('/odom', '/odometry')]),
        Node(package='cartographer_ros', executable='cartographer_occupancy_grid_node',
             parameters=[{'use_sim_time': use_sim_time}, {'resolution': 0.05}]),
        Node(package='rviz2', executable='rviz2', arguments=['-d', rviz_config],
             condition=IfCondition(LaunchConfiguration('rviz'))),
    ])
