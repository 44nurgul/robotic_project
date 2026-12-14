"""Bitirme simulasyonu: itmr_description/gazebo.launch.py + fuzyon altyapisi.

Baslatilanlar:
  - Gazebo dunyasi, robot, kopru, RViz (gazebo.launch.py'den)
  - world -> odom statik TF (robot (0, 0)'da dogdugu icin birim donusum)
  - target_ground_truth   : actor'larin gercek konumlari
  - sensor_health_monitor : /diagnostics
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    desc_pkg = get_package_share_directory('itmr_description')
    fusion_pkg = get_package_share_directory('itmr_fusion')

    behavior_arg = DeclareLaunchArgument('behavior', default_value='false')
    imu_plot_arg = DeclareLaunchArgument('imu_plot', default_value='false')

    sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(desc_pkg, 'launch', 'gazebo.launch.py')),
        launch_arguments={
            'behavior': LaunchConfiguration('behavior'),
            'imu_plot': LaunchConfiguration('imu_plot'),
        }.items(),
    )

    # Robot dunya orijininde dogdugu icin world == odom (baslangicta).
    world_to_odom = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        arguments=['--frame-id', 'world', '--child-frame-id', 'odom'],
        parameters=[{'use_sim_time': True}],
    )

    ground_truth = Node(
        package='itmr_fusion',
        executable='target_ground_truth',
        output='screen',
        parameters=[{
            'use_sim_time': True,
            'world_file': os.path.join(desc_pkg, 'worlds', 'itmr_world.sdf'),
        }],
    )

    health = Node(
        package='itmr_fusion',
        executable='sensor_health_monitor',
        output='screen',
        parameters=[os.path.join(fusion_pkg, 'config', 'sensor_health.yaml'),
                    {'use_sim_time': True}],
    )

    return LaunchDescription([
        behavior_arg, imu_plot_arg, sim, world_to_odom, ground_truth, health,
    ])
