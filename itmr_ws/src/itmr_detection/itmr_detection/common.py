"""Detektorlerin ortak parcalari: TF ile world'e donusum, kameradan zemin noktasi,
tespit mesaji olusturma.

Tum detektorler ciktiyi world cercevesinde, 2B konum + 2x2 kovaryans olarak verir.
Robot donerken bile tespitler sabit cercevede kalir; takipci bunu varsayar.
"""

import math

import numpy as np
from rclpy.time import Time
from tf2_ros import Buffer, TransformException, TransformListener
from vision_msgs.msg import Detection3D, ObjectHypothesisWithPose

WORLD = 'world'


def quat_to_rot(q):
    x, y, z, w = q.x, q.y, q.z, q.w
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


class TfHelper:
    """world <- sensor donusumunu (R, t) olarak verir."""

    def __init__(self, node):
        self.node = node
        self.buffer = Buffer()
        # TF ayri thread'de dinlenir; callback'ler TF mesajlarinin alinmasini geciktirmez
        self.listener = TransformListener(self.buffer, node, spin_thread=True)

    def lookup(self, frame, stamp, max_lag=0.1):
        """Olcum anindaki donusum. O an henuz TF'te yoksa (olcum TF'ten birkac ms yeni)
        beklemek yerine en son donusum kullanilir; fark max_lag'den buyukse olcum atilir."""
        try:
            tf = self.buffer.lookup_transform(WORLD, frame, Time.from_msg(stamp))
        except TransformException:
            try:
                tf = self.buffer.lookup_transform(WORLD, frame, Time())
            except TransformException as e:
                self.node.get_logger().warning(
                    f'TF yok ({WORLD} <- {frame}): {e}', throttle_duration_sec=2.0)
                return None
            lag = (Time.from_msg(stamp) - Time.from_msg(tf.header.stamp)).nanoseconds * 1e-9
            if abs(lag) > max_lag:
                self.node.get_logger().warning(
                    f'TF {lag:.3f} s eski, olcum atlandi ({frame})', throttle_duration_sec=2.0)
                return None
        tr = tf.transform.translation
        return quat_to_rot(tf.transform.rotation), np.array([tr.x, tr.y, tr.z])


class PinholeGround:
    """Kamera pikselinden zemin (z = 0) noktasi.

    Duz zemin ve bilinen kamera pozu varsayimi: nesnenin alt kenari (ayaklar,
    nesnenin tabani) zemine degiyor. Pikselin isini zeminle kesistirince konum
    cikar. Aci cok kesin, mesafe ise alt kenarin piksel hatasina hassas;
    kovaryans bu yuzden gorus dogrultusunda uzun bir elips olur.
    """

    def __init__(self, width, height, hfov):
        self.fx = (width / 2.0) / math.tan(hfov / 2.0)
        self.fy = self.fx                     # kare piksel
        self.cx = width / 2.0
        self.cy = height / 2.0
        self.width = width
        self.height = height

    def ground_point(self, u, v, R, t):
        ray = R @ np.array([(u - self.cx) / self.fx, (v - self.cy) / self.fy, 1.0])
        if ray[2] >= -1e-6:                   # ufkun ustu: zemine degmiyor
            return None
        s = -t[2] / ray[2]
        return (t + s * ray)[:2]

    def measure(self, u, v, R, t, sigma_u, sigma_v, center_offset, max_range):
        """(u, v) icin world konumu ve 2x2 kovaryans. Gecersizse None."""
        p = self.ground_point(u, v, R, t)
        if p is None:
            return None
        rng = np.linalg.norm(p - t[:2])
        if rng > max_range:
            return None
        # Kovaryans: piksel hatalarinin konuma etkisi (sayisal Jacobian)
        cols = []
        for du, dv, s in ((1.0, 0.0, sigma_u), (0.0, 1.0, sigma_v)):
            pp = self.ground_point(u + du, v + dv, R, t)
            pm = self.ground_point(u - du, v - dv, R, t)
            if pp is None or pm is None:
                return None
            cols.append((pp - pm) / 2.0 * s)
        J = np.column_stack(cols)
        cov = J @ J.T + np.eye(2) * 0.01      # en az 10 cm belirsizlik
        # Alt kenar nesnenin on yuzu; merkeze dogru kaydir
        direction = (p - t[:2]) / rng
        return p + direction * center_offset, cov


def make_detection(header, xy, cov, class_id, score, size=0.5):
    det = Detection3D()
    det.header = header
    det.bbox.center.position.x = float(xy[0])
    det.bbox.center.position.y = float(xy[1])
    det.bbox.center.orientation.w = 1.0
    det.bbox.size.x = det.bbox.size.y = float(size)
    hyp = ObjectHypothesisWithPose()
    hyp.hypothesis.class_id = class_id
    hyp.hypothesis.score = float(score)
    hyp.pose.pose = det.bbox.center
    c = [0.0] * 36                            # 6x6 (x, y, z, rx, ry, rz), sadece x-y dolu
    c[0], c[1], c[6], c[7] = cov[0, 0], cov[0, 1], cov[1, 0], cov[1, 1]
    hyp.pose.covariance = [float(v) for v in c]
    det.results.append(hyp)
    return det
