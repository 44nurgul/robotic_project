import os

from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription,
                            AppendEnvironmentVariable)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import xacro


def generate_launch_description():
    pkg_path = get_package_share_directory("itmr_description")

    def include(package, launch_file, arguments):
        path = os.path.join(get_package_share_directory(package), "launch", launch_file)
        return IncludeLaunchDescription(
            PythonLaunchDescriptionSource(path), launch_arguments=arguments.items())

    # ---------------- Launch argumanlari ----------------
    # Yanlis baslangic pozu testi icin: initial_x:=1.0 initial_y:=0.5
    pose_args = [
        DeclareLaunchArgument(name, default_value="0.0",
                              description="AMCL baslangic pozu")
        for name in ("initial_x", "initial_y", "initial_yaw")
    ]
    obstacle_arg = DeclareLaunchArgument(
        "obstacle", default_value="false",
        description="true: koridora haritada olmayan engeli ekle")

    # ---------------- Simulasyon ----------------
    world_path = os.path.join(pkg_path, "worlds", "itmr_final_world.sdf")
    robot_description = xacro.process_file(
        os.path.join(pkg_path, "urdf", "robot.urdf.xacro")).toxml()

    resource_path = AppendEnvironmentVariable(
        "GZ_SIM_RESOURCE_PATH", os.path.dirname(pkg_path))

    gazebo = include("ros_gz_sim", "gz_sim.launch.py",
                     {"gz_args": f"-r {world_path}", "on_exit_shutdown": "true"})

    robot_state_publisher = Node(
        package="robot_state_publisher", executable="robot_state_publisher",
        output="screen",
        parameters=[{"robot_description": robot_description, "use_sim_time": True}])

    # Haritanin (0,0)'i robotun haritalamada dogdugu nokta
    spawn_robot = Node(
        package="ros_gz_sim", executable="create", output="screen",
        parameters=[{"topic": "robot_description", "name": "itmrbot",
                     "x": 0.0, "y": 0.0, "z": 0.1}])

    bridge = Node(
        package="ros_gz_bridge", executable="parameter_bridge", output="screen",
        parameters=[{"config_file": os.path.join(pkg_path, "config", "gz_bridge.yaml")}])

    # Dunya dosyasi degismiyor, engel ayrica ekleniyor
    spawn_obstacle = Node(
        package="ros_gz_sim", executable="create", output="screen",
        name="spawn_obstacle",
        parameters=[{"file": os.path.join(pkg_path, "worlds", "new_obstacle.sdf"),
                     "name": "new_obstacle", "x": 2.0, "y": 0.0}],
        condition=IfCondition(LaunchConfiguration("obstacle")))

    # ---------------- Localization: kayitli harita + AMCL ----------------
    localization = include("itmr_description", "localization.launch.py", {
        "standalone": "false",
        "initial_x": LaunchConfiguration("initial_x"),
        "initial_y": LaunchConfiguration("initial_y"),
        "initial_yaw": LaunchConfiguration("initial_yaw"),
    })

    # ---------------- Navigation: sadece Nav2'nin navigasyon node'lari ----------------
    navigation = include("nav2_bringup", "navigation_launch.py", {
        "use_sim_time": "true",
        "params_file": os.path.join(pkg_path, "config", "nav2_params.yaml"),
    })

    # navigation_launch.py bunu baslatmiyor: node'lari sirayla configure + activate eder.
    # map_server ve amcl burada yok, onlari localization.launch.py yonetiyor.
    lifecycle_manager = Node(
        package="nav2_lifecycle_manager", executable="lifecycle_manager",
        name="lifecycle_manager_navigation", output="screen",
        parameters=[{
            "use_sim_time": True,
            "autostart": True,
            "node_names": ["controller_server", "smoother_server", "planner_server",
                           "behavior_server", "velocity_smoother", "collision_monitor",
                           "bt_navigator", "waypoint_follower"],
        }])

    rviz = Node(
        package="rviz2", executable="rviz2", output="screen",
        arguments=["-d", os.path.join(pkg_path, "rviz", "navigation.rviz")],
        parameters=[{"use_sim_time": True}])

    return LaunchDescription(pose_args + [
        obstacle_arg,
        resource_path, gazebo, robot_state_publisher, spawn_robot, bridge,
        spawn_obstacle, localization, navigation, lifecycle_manager, rviz,
    ])
