# ITMR-Bot

ITMR-Bot is a differential-drive mobile robot that we designed ourselves and simulated in Gazebo,
controlled through ROS 2. It maps an indoor environment, localizes itself in the saved map and drives
autonomously to goal points while avoiding obstacles that are not in the map.

| Step         | Package                            | Launch file              |
| ------------ | ---------------------------------- | ------------------------ |
| Mapping      | RTAB-Map (`rtabmap_slam`)          | `mapping.launch.py`      |
| Localization | AMCL (`nav2_amcl`)                 | `localization.launch.py` |
| Navigation   | Nav2 (NavFn planner, MPPI controller) | `navigation.launch.py` |

The robot also has an RGB camera, a thermal camera and an IMU from the midterm project.

## Team

| Member                | Final project                                                            | Midterm project                                                                           |
| --------------------- | ------------------------------------------------------------------------ | ----------------------------------------------------------------------------------------- |
| Zeynep Sude Akyüz     | Navigation: Nav2 setup, behavior tree, `goal_sender` node, new obstacle  | IMU, simulation world, `obstacle_avoider` node                                            |
| Nurgül Gün            | Localization: AMCL setup and tests                                       | LiDAR, thermal camera, diff drive, ROS–Gazebo bridge, joint states, `color_detector` node |
| Muaz Hamza Leventoğlu | Mapping: final world, RTAB-Map setup, saved map                          | Robot model, RGB camera, thermal world setup, launch files, RViz configuration            |

## Environment

- Ubuntu 26.04 LTS
- ROS 2 Lyrical
- Gazebo Jetty (gz-sim) with `ros_gz`
- RViz2

## Installation

1. Install ROS 2 Lyrical and Gazebo Jetty, then install the packages the project needs:

   ```bash
   sudo apt install \
     ros-lyrical-ros-gz \
     ros-lyrical-xacro \
     ros-lyrical-robot-state-publisher \
     ros-lyrical-joint-state-publisher-gui \
     ros-lyrical-rviz2 \
     ros-lyrical-rviz-imu-plugin \
     ros-lyrical-rqt-plot \
     ros-lyrical-rqt-image-view \
     ros-lyrical-teleop-twist-keyboard \
     ros-lyrical-teleop-twist-joy \
     ros-lyrical-joy \
     ros-lyrical-rtabmap-slam \
     ros-lyrical-navigation2 \
     ros-lyrical-nav2-bringup \
     python3-opencv python3-numpy
   ```

2. Clone the repository:

   ```bash
   git clone https://github.com/44nurgul/robotic_project.git
   cd robotic_project/itmr_ws
   ```

3. Install any missing dependencies with rosdep (optional if step 1 is done):

   ```bash
   source /opt/ros/lyrical/setup.bash
   rosdep install --from-paths src --ignore-src -y
   ```

4. Build the workspace and source it:

   ```bash
   colcon build --symlink-install
   source install/setup.bash
   ```

Run `source install/setup.bash` again in every new terminal you open before using `ros2` commands.

## Running

Run only one launch file at a time. Mapping and navigation both publish the `map` → `odom` transform.

### 1. Mapping

Start the world, the robot, RTAB-Map and RViz:

```bash
ros2 launch itmr_description mapping.launch.py
```

Drive the robot through all rooms from a second terminal (or use a gamepad with `joystick:=true`):

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```

Save the map from the `itmr_ws` directory while mapping is still running. This overwrites the saved map:

```bash
ros2 run nav2_map_server map_saver_cli -f src/itmr_description/maps/itmr_map
```

The map used in the project is already in `itmr_ws/src/itmr_description/maps/` (`itmr_map.pgm`, `itmr_map.yaml`).

### 2. Localization

Start the robot in the saved map with AMCL and without SLAM, then drive it with the keyboard:

```bash
ros2 launch itmr_description localization.launch.py
```

To test a wrong initial pose, add an offset. The estimate converges while the robot moves:

```bash
ros2 launch itmr_description localization.launch.py initial_x:=1.0 initial_y:=0.5
```

If it does not converge, set the pose with **2D Pose Estimate** in RViz.

### 3. Navigation

Start the saved map, AMCL, Nav2 and RViz. `obstacle:=true` adds a box to the corridor that is not in the map:

```bash
ros2 launch itmr_description navigation.launch.py obstacle:=true
```

Send the robot to three goals in sequence from a second terminal:

```bash
ros2 run itmr_behavior goal_sender
```

Single goals can be sent with **2D Goal Pose** in RViz. `initial_x`, `initial_y` and `initial_yaw` also work here.

### Midterm modes

These use the midterm world. Do not run `obstacle_avoider` together with navigation, because both publish `/cmd_vel`.

**Simulation only.** This starts the Gazebo world, spawns the robot, and starts the ROS–Gazebo bridge,
RViz and the `color_detector` node:

```bash
ros2 launch itmr_description gazebo.launch.py
```

**Simulation with obstacle avoidance.** This also starts the `obstacle_avoider` node, so the robot
drives on its own:

```bash
ros2 launch itmr_description gazebo.launch.py behavior:=true
```

**Manual driving.** Run this in a second terminal, with `behavior:=false`:

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard
# or send a single command:
ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.2}, angular: {z: 0.0}}"
```

**Robot model only.** This opens RViz with joint sliders and does not start Gazebo:

```bash
ros2 launch itmr_description display.launch.py
```

## Sensors and Topics

| Sensor         | Topic                | Message type                | Visualization        |
| -------------- | -------------------- | --------------------------- | -------------------- |
| 2D LiDAR       | `/scan`              | `sensor_msgs/msg/LaserScan` | RViz LaserScan       |
| RGB camera     | `/camera/image_raw`  | `sensor_msgs/msg/Image`     | RViz Camera          |
| IMU            | `/imu`               | `sensor_msgs/msg/Imu`       | RViz Imu, `rqt_plot` |
| Thermal camera | `/thermal/image_raw` | `sensor_msgs/msg/Image`     | RViz Camera          |
| Odometry       | `/odom`              | `nav_msgs/msg/Odometry`     | TF                   |

The robot accepts velocity commands on `/cmd_vel` (`geometry_msgs/msg/Twist`).
The TF tree is `map` → `odom` → `base_footprint` → `base_link` → sensor frames.

To check a sensor, run `ros2 topic echo <topic> --once` or `ros2 topic hz <topic>`.

## Nodes (`itmr_behavior`)

- **`goal_sender`**: sends three goals (living room, storage, office) to Nav2 one after another and
  reports how many were reached.
- **`obstacle_avoider`**: subscribes to `/scan` and publishes `/cmd_vel`. If the closest obstacle in the
  front ±45° is nearer than 1.0 m, the robot turns in place toward the more open side. It drives forward
  again once the front is clear beyond 1.4 m.
- **`color_detector`**: subscribes to `/camera/image_raw` and publishes `/detected_color`
  (`std_msgs/msg/String`) when a red, green or blue object is visible.

## Repository Structure

```
itmr_ws/src/
├── itmr_description/
│   ├── launch/         # mapping, localization, navigation and midterm launch files
│   ├── config/         # RTAB-Map, AMCL, Nav2, behavior tree and bridge settings
│   ├── maps/           # saved map (.pgm + .yaml)
│   ├── rviz/           # RViz configurations
│   ├── urdf/, meshes/  # robot model and sensors
│   └── worlds/         # final world, midterm world and the new obstacle
└── itmr_behavior/      # goal_sender, obstacle_avoider and color_detector nodes
```

## Troubleshooting

- If `ros2` cannot find a package, the terminal is not sourced. Run `source install/setup.bash`.
- If Gazebo misbehaves after a crash, stop any leftover processes with `pkill -f "gz sim"` and launch again.
- If the robot does not appear after restarting a launch file, stop it, wait a few seconds and start it again.

## Credits and License

The Rescue Randy human model is from OpenRobotics on Gazebo Fuel, and a copy is included in the repository. The project is licensed under Apache-2.0.
