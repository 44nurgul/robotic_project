# Robotu sirayla uc hedefe gonderir (Nav2 NavigateToPose).
import math
import sys

import rclpy
from geometry_msgs.msg import PoseStamped
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult
from rclpy.parameter import Parameter

# (ad, x [m], y [m], yaw [rad]) - harita koordinatlari
GOALS = [
    ("living room", 5.5, 3.5, 0.0),
    ("storage", 5.5, -3.0, -math.pi / 2),
    ("office", -4.5, -3.5, math.pi),
]


def make_pose(navigator, x, y, yaw):
    pose = PoseStamped()
    pose.header.frame_id = "map"
    pose.header.stamp = navigator.get_clock().now().to_msg()
    pose.pose.position.x = x
    pose.pose.position.y = y
    pose.pose.orientation.z = math.sin(yaw / 2)
    pose.pose.orientation.w = math.cos(yaw / 2)
    return pose


def main():
    rclpy.init()
    navigator = BasicNavigator()
    navigator.set_parameters([Parameter("use_sim_time", value=True)])
    log = navigator.get_logger()

    # "amcl" verilseydi baslangic pozunu (0,0) olarak yeniden yayinlayabilirdi
    navigator.waitUntilNav2Active(localizer="bt_navigator")

    reached = 0
    try:
        for i, (name, x, y, yaw) in enumerate(GOALS, start=1):
            log.info(f"Goal {i}/{len(GOALS)}: {name} ({x}, {y})")
            navigator.goToPose(make_pose(navigator, x, y, yaw))
            while not navigator.isTaskComplete():
                pass  # isTaskComplete kendi icinde kisa sure bekler

            if navigator.getResult() == TaskResult.SUCCEEDED:
                reached += 1
                log.info(f"Reached: {name}")
            else:
                log.error(f"Failed: {name}")
        log.info(f"Finished: {reached}/{len(GOALS)} goals reached")
    except KeyboardInterrupt:
        navigator.cancelTask()

    navigator.destroy_node()
    rclpy.try_shutdown()
    sys.exit(0 if reached == len(GOALS) else 1)


if __name__ == "__main__":
    main()
