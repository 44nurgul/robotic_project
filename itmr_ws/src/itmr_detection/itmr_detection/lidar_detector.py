"""LiDAR tespitcisi: /scan -> /detections/lidar

Yontem (oklid kumeleme):
  1. Gecerli isinlar LiDAR cercevesinde (x, y) noktalarina cevrilir.
  2. Birbirine cluster_dist'ten yakin noktalar ayni kumeye girer. Boylece insanin
     iki bacagi (arada bosluk olsa da) tek hedef olur.
  3. Genisligi (kumedeki en uzak iki nokta) [min_width, max_width] araliginda ve
     en az min_points noktali kumeler hedeftir. Uzun duvarlar elenir.
  4. Kume merkezi, LiDAR yalnizca on yuzu gordugu icin isin dogrultusunda
     center_offset kadar ileri kaydirilir.
Kovaryans: menzil ve aci gurultusu + kumenin genisligi kadar konum belirsizligi.
"""

import math

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import connected_components
from scipy.spatial import cKDTree
from scipy.spatial.distance import pdist
from sensor_msgs.msg import LaserScan
from vision_msgs.msg import Detection3DArray

from itmr_detection.common import WORLD, TfHelper, make_detection


class LidarDetector(Node):

    def __init__(self):
        super().__init__('lidar_detector')
        p = self.declare_parameter
        self.cluster_dist = p('cluster_dist', 0.35).value
        self.min_points = p('min_points', 3).value
        self.min_width = p('min_width', 0.05).value
        self.max_width = p('max_width', 1.3).value
        self.center_offset = p('center_offset', 0.15).value
        self.sigma_r = p('sigma_range', 0.05).value
        self.sigma_b = p('sigma_bearing', 0.02).value

        self.tf = TfHelper(self)
        self.pub = self.create_publisher(Detection3DArray, '/detections/lidar', 10)
        self.create_subscription(LaserScan, '/scan', self.on_scan, qos_profile_sensor_data)

    def clusters(self, scan):
        r = np.asarray(scan.ranges)
        ang = scan.angle_min + np.arange(len(r)) * scan.angle_increment
        valid = np.isfinite(r) & (r > scan.range_min) & (r < scan.range_max)
        pts = np.column_stack((r[valid] * np.cos(ang[valid]), r[valid] * np.sin(ang[valid])))
        if len(pts) == 0:
            return []
        pairs = cKDTree(pts).query_pairs(self.cluster_dist, output_type='ndarray')
        graph = coo_matrix((np.ones(len(pairs)), (pairs[:, 0], pairs[:, 1])),
                           shape=(len(pts), len(pts)))
        n, labels = connected_components(graph, directed=False)
        return [pts[labels == k] for k in range(n)]

    def on_scan(self, scan):
        pose = self.tf.lookup(scan.header.frame_id, scan.header.stamp)
        if pose is None:
            return
        R, t = pose
        R2 = R[:2, :2]

        out = Detection3DArray()
        out.header.stamp = scan.header.stamp
        out.header.frame_id = WORLD
        for pts in self.clusters(scan):
            if len(pts) < self.min_points:
                continue
            width = float(pdist(pts).max())
            if not self.min_width <= width <= self.max_width:
                continue
            c = pts.mean(axis=0)
            rng = np.linalg.norm(c)
            bearing = math.atan2(c[1], c[0])
            c = c + c / rng * self.center_offset

            # Kutupsal (menzil, aci) gurultusunu kartezyene tasi
            J = np.array([[math.cos(bearing), -rng * math.sin(bearing)],
                          [math.sin(bearing), rng * math.cos(bearing)]])
            cov = J @ np.diag([self.sigma_r ** 2, self.sigma_b ** 2]) @ J.T
            cov += np.eye(2) * (width / 4.0) ** 2

            xy = R2 @ c + t[:2]
            cov_w = R2 @ cov @ R2.T
            out.detections.append(make_detection(out.header, xy, cov_w, '', 1.0, width))
        self.pub.publish(out)


def main():
    rclpy.init()
    node = LidarDetector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
