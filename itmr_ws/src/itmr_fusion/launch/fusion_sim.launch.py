"""Bitirme simulasyonu: itmr_description/gazebo.launch.py + fuzyon zinciri.

Baslatilanlar:
  - Gazebo dunyasi, robot, kopru, RViz (gazebo.launch.py'den)
  - world_localizer: world -> odom (gercek pozla odometri kaymasi duzeltmesi)
  - fusion_pipeline.launch.py: tespit, yerel izler, saglik, fuzyon, ground truth

Ornek:
  ros2 launch itmr_fusion fusion_sim.launch.py spin:=true
  ros2 launch itmr_fusion fusion_sim.launch.py weighting:=fixed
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

    args = [
        DeclareLaunchArgument('behavior', default_value='false'),
        DeclareLaunchArgument('imu_plot', default_value='false'),
        DeclareLaunchArgument('weighting', default_value='health_consistency'),
        DeclareLaunchArgument('spin', default_value='false'),
        DeclareLaunchArgument('spin_speed', default_value='0.25'),
    ]

    sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(desc_pkg, 'launch', 'gazebo.launch.py')),
        launch_arguments={
            'behavior': LaunchConfiguration('behavior'),
            'imu_plot': LaunchConfiguration('imu_plot'),
        }.items(),
    )

    # world -> odom: robotun gercek pozuyla odometri kaymasini duzeltir
    world_to_odom = Node(
        package='itmr_fusion',
        executable='world_localizer',
        parameters=[{'use_sim_time': True}],
        output='screen',
    )

    pipeline = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(fusion_pkg, 'launch', 'fusion_pipeline.launch.py')),
        launch_arguments={
            'weighting': LaunchConfiguration('weighting'),
            'spin': LaunchConfiguration('spin'),
            'spin_speed': LaunchConfiguration('spin_speed'),
        }.items(),
    )

    return LaunchDescription(args + [sim, world_to_odom, pipeline])
