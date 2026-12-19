"""Запуск вузлів курсового проєкту.

ros2 launch fpv_course mission.launch.py                       # базові параметри
ros2 launch fpv_course mission.launch.py experiment:=margin_0_9
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, OpaqueFunction, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def nodes(context):
    share = get_package_share_directory('fpv_course')
    params = [os.path.join(share, 'config', 'mission.yaml')]
    experiment = LaunchConfiguration('experiment').perform(context)
    if experiment:
        params.append(os.path.join(share, 'config', 'experiments', experiment + '.yaml'))
    tag = LaunchConfiguration('tag').perform(context)
    mission_params = params + ([{'experiment_tag': tag}] if tag else [])

    safety = Node(package='fpv_course', executable='safety_monitor',
                  name='safety_monitor', parameters=params, output='screen')
    mission = Node(package='fpv_course', executable='mission',
                   name='mission', parameters=mission_params, output='screen')
    # місія завершилась (посадка або помилка) -> зупиняємо й монітор безпеки
    stop_all = RegisterEventHandler(OnProcessExit(
        target_action=mission, on_exit=[EmitEvent(event=Shutdown(reason='mission finished'))]))
    return [safety, mission, stop_all]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('experiment', default_value='',
                              description='файл з config/experiments без .yaml'),
        DeclareLaunchArgument('tag', default_value='',
                              description='позначка запуску: static, dynamic, static_dynamic'),
        OpaqueFunction(function=nodes),
    ])
