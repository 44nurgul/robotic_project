"""Sensor basina yerel takipci: /detections/<sensor> -> /tracks/<sensor>

Her sensor icin ayri bir ornegi calisir (parametre: sensor).
Her tespit mesajinda:
  1. Predict  : tum izleri mesajin zamanina tasi (sabit hiz KF).
  2. Esleme   : Mahalanobis kapisi + GNN (Macar algoritmasi, en kucuk toplam maliyet).
  3. Update   : eslesen izleri olcumle guncelle.
  4. Yonetim  : eslesmeyen tespitten yeni (TENTATIVE) iz; confirm_hits kez
                guncellenen iz CONFIRMED; uzun sure guncellenmeyen iz silinir.
"""

from collections import Counter

import numpy as np
import rclpy
from rclpy.node import Node
from scipy.optimize import linear_sum_assignment
from vision_msgs.msg import Detection3DArray
from visualization_msgs.msg import MarkerArray

from itmr_fusion import kf
from itmr_fusion.track_io import make_track, stamp_to_sec, track_markers
from itmr_msgs.msg import Track, TrackArray

COLORS = {'lidar': (0.2, 0.6, 1.0, 1.0), 'camera': (1.0, 0.8, 0.1, 1.0),
          'thermal': (1.0, 0.3, 0.2, 1.0)}
BIG = 1e6


class LocalTrack:

    def __init__(self, tid, z, R, t, v0):
        self.id = tid
        self.x = np.array([z[0], z[1], 0.0, 0.0])
        self.P = np.zeros((4, 4))
        self.P[:2, :2] = R
        self.P[2, 2] = self.P[3, 3] = v0 ** 2
        self.t = t
        self.last_update = t
        self.hits = 1
        self.classes = Counter()
        self.updated = True


class LocalTracker(Node):

    def __init__(self):
        super().__init__('local_tracker')
        p = self.declare_parameter
        self.sensor = p('sensor', 'lidar').value
        self.q_accel = p('q_accel', 0.5).value          # m/s^2
        self.gate = p('gate', 9.21).value                # chi2(2 sd), %99
        self.confirm_hits = p('confirm_hits', 3).value
        self.tentative_timeout = p('tentative_timeout', 0.5).value
        self.confirmed_timeout = p('confirmed_timeout', 1.5).value
        self.v0 = p('initial_velocity_std', 1.0).value  # yeni izin hiz belirsizligi (m/s)

        self.tracks = []
        self.next_id = 1
        self.last_t = None
        self.pub = self.create_publisher(TrackArray, f'/tracks/{self.sensor}', 10)
        self.marker_pub = self.create_publisher(MarkerArray, f'/tracks/{self.sensor}/markers', 10)
        self.create_subscription(Detection3DArray, f'/detections/{self.sensor}',
                                 self.on_detections, 10)
        self.get_logger().info(f'{self.sensor} takipcisi hazir')

    def on_detections(self, msg):
        t = stamp_to_sec(msg.header.stamp)
        if self.last_t is not None and t < self.last_t:
            return                                       # eski mesaj (sira disi)
        self.last_t = t

        zs, Rs, cls = [], [], []
        for d in msg.detections:
            h = d.results[0]
            c = np.array(h.pose.covariance).reshape(6, 6)
            zs.append(np.array([h.pose.pose.position.x, h.pose.pose.position.y]))
            Rs.append(c[:2, :2])
            cls.append(h.hypothesis.class_id)

        for trk in self.tracks:
            trk.x, trk.P = kf.predict(trk.x, trk.P, t - trk.t, self.q_accel)
            trk.t = t
            trk.updated = False

        # Maliyet matrisi: iz tahmini ile tespit arasindaki Mahalanobis mesafesi^2
        unmatched = set(range(len(zs)))
        if self.tracks and zs:
            cost = np.full((len(self.tracks), len(zs)), BIG)
            for i, trk in enumerate(self.tracks):
                for j, z in enumerate(zs):
                    d2 = kf.mahalanobis2(z, Rs[j], trk.x[:2], trk.P[:2, :2])
                    if d2 < self.gate:
                        cost[i, j] = d2
            for i, j in zip(*linear_sum_assignment(cost)):
                if cost[i, j] >= BIG:
                    continue
                trk = self.tracks[i]
                trk.x, trk.P = kf.update(trk.x, trk.P, zs[j], Rs[j])
                trk.last_update = t
                trk.hits += 1
                trk.updated = True
                if cls[j]:
                    trk.classes[cls[j]] += 1
                unmatched.discard(j)

        for j in unmatched:
            trk = LocalTrack(self.next_id, zs[j], Rs[j], t, self.v0)
            if cls[j]:
                trk.classes[cls[j]] += 1
            self.tracks.append(trk)
            self.next_id += 1

        self.tracks = [trk for trk in self.tracks if t - trk.last_update <= (
            self.confirmed_timeout if trk.hits >= self.confirm_hits else self.tentative_timeout)]
        self.publish(msg.header)

    def publish(self, header):
        out = TrackArray()
        out.header = header
        out.source = self.sensor
        for trk in self.tracks:
            if trk.hits < self.confirm_hits:
                status = Track.TENTATIVE
            else:
                status = Track.CONFIRMED if trk.updated else Track.COASTING
            cls = trk.classes.most_common(1)[0][0] if trk.classes else ''
            conf = min(1.0, trk.hits / (2.0 * self.confirm_hits))
            out.tracks.append(make_track(header, trk.id, self.sensor, cls, status,
                                         trk.x, trk.P, trk.last_update, trk.hits, conf))
        self.pub.publish(out)

        shown = [trk for trk in out.tracks if trk.status != Track.TENTATIVE]
        color = COLORS.get(self.sensor, (0.8, 0.8, 0.8, 1.0))
        self.marker_pub.publish(MarkerArray(markers=track_markers(
            header, self.sensor, shown, color, f'{self.sensor[0].upper()}')))


def main():
    rclpy.init()
    node = LocalTracker()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
