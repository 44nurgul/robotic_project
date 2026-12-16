"""Fuzyon zinciri (simulasyon olmadan; Gazebo ayrica calisiyor olmali).

  tespit     : lidar_detector, camera_detector, thermal_detector  -> /detections/<sensor>
  yerel iz   : local_tracker_<sensor> (KF + GNN)                  -> /tracks/<sensor>
  saglik     : sensor_health_monitor                              -> /diagnostics
  fuzyon     : track_fusion (CI + guvenilirlik)                   -> /tracks/fused
  referans   : target_ground_truth                                -> /targets/ground_truth

Argumanlar:
  weighting:=fixed|health|health_consistency   (varsayilan health_consistency)
  spin:=true        robot yerinde yavasca doner (tum nesneleri gormek icin)
  spin_speed:=0.25  rad/s
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

SENSORS = ['lidar', 'camera', 'thermal']


def generate_launch_description():
    desc_pkg = get_package_share_directory('itmr_description')
    fusion_cfg = os.path.join(get_package_share_directory('itmr_fusion'), 'config')
    det_cfg = os.path.join(get_package_share_directory('itmr_detection'), 'config',
                           'detection.yaml')
    sim_time = {'use_sim_time': True}

    args = [
        DeclareLaunchArgument('weighting', default_value='health_consistency'),
        DeclareLaunchArgument('spin', default_value='false'),
        DeclareLaunchArgument('spin_speed', default_value='0.25'),
    ]

    nodes = []
    for s in SENSORS:
        nodes.append(Node(package='itmr_detection', executable=f'{s}_detector',
                          parameters=[det_cfg, sim_time], output='screen'))
        nodes.append(Node(package='itmr_fusion', executable='local_tracker',
                          name=f'local_tracker_{s}',
                          parameters=[os.path.join(fusion_cfg, 'local_tracker.yaml'), sim_time,
                                      {'sensor': s}],
                          output='screen'))

    nodes += [
        Node(package='itmr_fusion', executable='sensor_health_monitor',
             parameters=[os.path.join(fusion_cfg, 'sensor_health.yaml'), sim_time],
             output='screen'),
        Node(package='itmr_fusion', executable='track_fusion',
             parameters=[os.path.join(fusion_cfg, 'fusion.yaml'), sim_time,
                         {'weighting': LaunchConfiguration('weighting')}],
             output='screen'),
        Node(package='itmr_fusion', executable='target_ground_truth',
             parameters=[sim_time,
                         {'world_file': os.path.join(desc_pkg, 'worlds', 'itmr_world.sdf')}],
             output='screen'),
    ]

    # Yerinde donme: sabit acisal hiz komutu
    spin = ExecuteProcess(
        cmd=['ros2', 'topic', 'pub', '-r', '10', '/cmd_vel', 'geometry_msgs/msg/Twist',
             ['{angular: {z: ', LaunchConfiguration('spin_speed'), '}}']],
        condition=IfCondition(LaunchConfiguration('spin')),
        output='log',
    )

    return LaunchDescription(args + nodes + [spin])
