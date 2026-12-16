"""world -> odom duzeltmesi: robotun gercek pozuyla tekerlek odometrisinin kaymasini giderir.

TF agaci: world -> odom -> base_footprint -> sensorler
  odom -> base_footprint : DiffDrive (tekerlek odometrisi; donerken kayar)
  world -> odom          : bu node
Her gercek poz mesajinda:
  T_world_odom = T_world_base (gercek) * inverse(T_odom_base (odometri))
Boylece world -> base_footprint her zaman gercek pozu verir (AMCL'nin map -> odom
duzeltmesiyle ayni kalip). Teklif formundaki "platform konumu bilinir" varsayimi.
"""

from collections import deque

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped, TransformStamped
from rclpy.node import Node
from rclpy.time import Time
from tf2_ros import Buffer, TransformBroadcaster, TransformException, TransformListener

from itmr_detection.common import quat_to_rot


def stamp_sec(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


def rot_to_quat(R):
    w = np.sqrt(max(0.0, 1.0 + R[0, 0] + R[1, 1] + R[2, 2])) / 2.0
    x = np.sqrt(max(0.0, 1.0 + R[0, 0] - R[1, 1] - R[2, 2])) / 2.0
    y = np.sqrt(max(0.0, 1.0 - R[0, 0] + R[1, 1] - R[2, 2])) / 2.0
    z = np.sqrt(max(0.0, 1.0 - R[0, 0] - R[1, 1] + R[2, 2])) / 2.0
    x = np.copysign(x, R[2, 1] - R[1, 2])
    y = np.copysign(y, R[0, 2] - R[2, 0])
    z = np.copysign(z, R[1, 0] - R[0, 1])
    return x, y, z, w


def homogeneous(q, p):
    T = np.eye(4)
    T[:3, :3] = quat_to_rot(q)
    T[:3, 3] = [p.x, p.y, p.z]
    return T


class WorldLocalizer(Node):

    def __init__(self):
        super().__init__('world_localizer')
        self.world = self.declare_parameter('world_frame', 'world').value
        self.odom = self.declare_parameter('odom_frame', 'odom').value
        self.base = self.declare_parameter('base_frame', 'base_footprint').value
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self, spin_thread=True)
        self.broadcaster = TransformBroadcaster(self)
        self.max_dt = self.declare_parameter('max_time_diff', 0.03).value
        self.poses = deque(maxlen=100)      # (t, T_world_base) gercek poz gecmisi
        self.last_odom_t = None
        self.create_subscription(PoseStamped, '/robot/true_pose', self.on_pose, 10)

    def on_pose(self, msg):
        self.poses.append((stamp_sec(msg.header.stamp),
                           homogeneous(msg.pose.orientation, msg.pose.position)))
        # En son odometri TF'i (beklemeden) ve ayni ana en yakin gercek poz
        try:
            tf = self.buffer.lookup_transform(self.odom, self.base, Time())
        except TransformException as e:
            self.get_logger().warning(f'odometri TF yok: {e}', throttle_duration_sec=2.0)
            return
        t_odom = stamp_sec(tf.header.stamp)
        if t_odom == self.last_odom_t:
            return                          # bu odometri ani icin zaten yayinlandi
        t_pose, T_wb = min(self.poses, key=lambda p: abs(p[0] - t_odom))
        if abs(t_pose - t_odom) > self.max_dt:
            return
        self.last_odom_t = t_odom
        T_ob = homogeneous(tf.transform.rotation, tf.transform.translation)
        T_wo = T_wb @ np.linalg.inv(T_ob)

        out = TransformStamped()
        out.header.stamp = tf.header.stamp
        out.header.frame_id = self.world
        out.child_frame_id = self.odom
        out.transform.translation.x, out.transform.translation.y, out.transform.translation.z = \
            (float(v) for v in T_wo[:3, 3])
        q = rot_to_quat(T_wo[:3, :3])
        (out.transform.rotation.x, out.transform.rotation.y,
         out.transform.rotation.z, out.transform.rotation.w) = (float(v) for v in q)
        self.broadcaster.sendTransform(out)


def main():
    rclpy.init()
    node = WorldLocalizer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
