import os

from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription,
                            AppendEnvironmentVariable, GroupAction)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from ament_index_python.packages import get_package_share_directory
import xacro


def generate_launch_description():
    pkg_path = get_package_share_directory("itmr_description")

    # ---------------- Launch argumanlari ----------------
    map_arg = DeclareLaunchArgument(
        "map",
        default_value=os.path.join(pkg_path, "maps", "itmr_map.yaml"),
        description="Yuklenecek harita (.yaml)")
    x_arg = DeclareLaunchArgument("initial_x", default_value="0.0",
                                  description="AMCL baslangic x (m)")
    y_arg = DeclareLaunchArgument("initial_y", default_value="0.0",
                                  description="AMCL baslangic y (m)")
    yaw_arg = DeclareLaunchArgument("initial_yaw", default_value="0.0",
                                    description="AMCL baslangic yonu (rad)")
    standalone_arg = DeclareLaunchArgument(
        "standalone", default_value="true",
        description="true: Gazebo + robot + RViz'i de baslat")

    amcl_params = os.path.join(pkg_path, "config", "amcl.yaml")

    # ---------------- Localization cekirdegi ----------------
    # Haritayi dosyadan okuyup /map topic'inde yayinlar
    map_server = Node(
        package="nav2_map_server",
        executable="map_server",
        name="map_server",
        output="screen",
        parameters=[{
            "yaml_filename": LaunchConfiguration("map"),
            "use_sim_time": True,
        }])

    # Parcacik filtresi: /scan + /odom + /map -> map->odom TF
    amcl = Node(
        package="nav2_amcl",
        executable="amcl",
        name="amcl",
        output="screen",
        parameters=[
            amcl_params,
            {   # launch argumanlari yaml'daki baslangic pozunun uzerine yazar
                "initial_pose.x": ParameterValue(LaunchConfiguration("initial_x"), value_type=float),
                "initial_pose.y": ParameterValue(LaunchConfiguration("initial_y"), value_type=float),
                "initial_pose.yaw": ParameterValue(LaunchConfiguration("initial_yaw"), value_type=float),
            },
        ])

    # map_server ve amcl lifecycle node'u: sirayla configure + activate eder
    lifecycle_manager = Node(
        package="nav2_lifecycle_manager",
        executable="lifecycle_manager",
        name="lifecycle_manager_localization",
        output="screen",
        parameters=[{
            "use_sim_time": True,
            "autostart": True,
            "node_names": ["map_server", "amcl"],   # sira onemli: once harita
        }])

    # ---------------- Simulasyon (standalone:=true) ----------------
    robot_description = xacro.process_file(
        os.path.join(pkg_path, "urdf", "robot.urdf.xacro")).toxml()
    world_path = os.path.join(pkg_path, "worlds", "itmr_final_world.sdf")

    simulation = GroupAction(
        condition=IfCondition(LaunchConfiguration("standalone")),
        actions=[
            AppendEnvironmentVariable("GZ_SIM_RESOURCE_PATH", os.path.dirname(pkg_path)),
            Node(package="robot_state_publisher", executable="robot_state_publisher",
                 output="screen",
                 parameters=[{"robot_description": robot_description, "use_sim_time": True}]),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(os.path.join(
                    get_package_share_directory("ros_gz_sim"), "launch", "gz_sim.launch.py")),
                launch_arguments={"gz_args": f"-r {world_path}",
                                  "on_exit_shutdown": "true"}.items()),
            # Haritalamadaki ile ayni noktada dogmali: haritanin (0,0)'i burasi
            Node(package="ros_gz_sim", executable="create", output="screen",
                 parameters=[{"topic": "robot_description", "name": "itmrbot",
                              "x": 0.0, "y": 0.0, "z": 0.1}]),
            Node(package="ros_gz_bridge", executable="parameter_bridge", output="screen",
                 parameters=[{"config_file": os.path.join(pkg_path, "config", "gz_bridge.yaml")}]),
            Node(package="rviz2", executable="rviz2", output="screen",
                 arguments=["-d", os.path.join(pkg_path, "rviz", "localization.rviz")],
                 parameters=[{"use_sim_time": True}]),
        ])

    return LaunchDescription([
        map_arg, x_arg, y_arg, yaw_arg, standalone_arg,
        simulation,
        map_server, amcl, lifecycle_manager,
    ])
