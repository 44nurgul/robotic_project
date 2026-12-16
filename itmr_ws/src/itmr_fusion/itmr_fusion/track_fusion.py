"""Iz-iz fuzyon: /tracks/<sensor> + /diagnostics -> /tracks/fused

Her dongude (rate Hz):
  1. Zamansal hizalama: her sensorun son izleri KF predict ile simdiki ana tasinir.
  2. Guvenilirlik   : r_s = saglik_s * tutarlilik_s  (0..1)
       saglik     : sensor_health_monitor'un health_score'u (hiz, gecikme, kesinti)
       tutarlilik : sensorun izleri digerlerinin fuzyonuyla ne kadar uyusuyor.
                    d^2 (Mahalanobis^2) dogru kovaryanslarda ortalama 2 olmali (chi2, 2 sd).
                    Ortalama daha buyukse sensor belirsizligini kucuk gosteriyor:
                    tutarlilik = 2 / ortalama(d^2)  (en fazla 1).
  3. Kovaryans sisirme: P_s' = P_s / r_s. Guvenilmez sensorun etkisi kendiliginden azalir.
  4. Iz eslestirme  : sensorler sirayla eklenir; her sensorun izleri mevcut gruplarla
                      Mahalanobis kapisi + GNN ile eslesir, eslesmeyen yeni grup olur.
                      Kapi sensorlerin kendi (sisirilmemis) kovaryanslariyla hesaplanir.
  5. Birlestirme    : her grup Covariance Intersection ile tek ize indirilir.
  6. Kimlik         : grubun uyeleri onceki dongudeki fuzyon iziyle ortaksa ayni kimlik.

weighting parametresi: fixed (r = 1), health, health_consistency.
"""

from collections import deque

import numpy as np
import rclpy
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from rclpy.node import Node
from scipy.optimize import linear_sum_assignment
from std_msgs.msg import Header
from visualization_msgs.msg import MarkerArray

from itmr_fusion import kf
from itmr_fusion.track_io import (make_track, sec_to_stamp, stamp_to_sec, track_markers,
                                  track_state)
from itmr_msgs.msg import Track, TrackArray

BIG = 1e6
CLASS_PRIORITY = ['camera', 'thermal', 'lidar']   # sinifi once kameradan al


class Input:
    """Bir sensorun fuzyon anina tasinmis tek izi."""

    def __init__(self, sensor, trk, x, P, P_raw):
        self.sensor = sensor
        self.key = f'{sensor}:{trk.id}'
        self.class_id = trk.class_id
        self.x = x
        self.P = P          # guvenilirlikle sisirilmis
        self.P_raw = P_raw  # sensorun kendi soyledigi


class Group:
    """Ayni hedefe ait izler.

    x, P   : guvenilirlikle sisirilmis kovaryanslarla CI (fuzyon sonucu)
    xg, Pg : sensorlerin kendi kovaryanslariyla CI (sadece eslestirme kapisi icin)
    Eslestirmede sisirilmis kovaryans kullanilsaydi, guvenilirligi dusen sensorun kapisi
    genisler, yanlis eslesme artar, tutarlilik daha da duserdi (geri besleme dongusu).
    """

    def __init__(self, inp):
        self.members = [inp]
        self.x, self.P = inp.x, inp.P
        self.xg, self.Pg = inp.x, inp.P_raw

    def add(self, inp):
        self.members.append(inp)
        self.x, self.P, _ = kf.covariance_intersection(
            [m.x for m in self.members], [m.P for m in self.members])
        self.xg, self.Pg, _ = kf.covariance_intersection(
            [m.x for m in self.members], [m.P_raw for m in self.members])


class TrackFusion(Node):

    def __init__(self):
        super().__init__('track_fusion')
        p = self.declare_parameter
        self.sensors = p('sensors', ['lidar', 'camera', 'thermal']).value
        self.weighting = p('weighting', 'health_consistency').value
        self.q_accel = p('q_accel', 0.5).value
        self.gate = p('gate', 9.21).value
        self.input_timeout = p('input_timeout', 1.0).value
        self.min_rel = p('min_reliability', 0.05).value
        self.window = p('consistency_window', 5.0).value
        self.min_samples = p('consistency_min_samples', 10).value
        self.id_memory = p('id_memory_sec', 2.0).value
        self.frame = p('frame_id', 'world').value
        rate = p('rate', 10.0).value
        self.health_key = {s: p(f'health_key.{s}', s).value for s in self.sensors}

        self.latest = {}                                   # sensor -> TrackArray
        self.health = {}                                   # health_key -> score
        self.d2 = {s: deque() for s in self.sensors}       # (t, d^2) tutarlilik penceresi
        self.prev = {}                                     # fused id -> (uyeler, x, t)
        self.next_id = 1

        for s in self.sensors:
            self.create_subscription(TrackArray, f'/tracks/{s}',
                                     lambda m, s=s: self.latest.__setitem__(s, m), 10)
        self.create_subscription(DiagnosticArray, '/diagnostics', self.on_diag, 10)
        self.pub = self.create_publisher(TrackArray, '/tracks/fused', 10)
        self.marker_pub = self.create_publisher(MarkerArray, '/tracks/fused/markers', 10)
        self.rel_pub = self.create_publisher(DiagnosticArray, '/fusion/reliability', 10)
        self.create_timer(1.0 / rate, self.step)
        self.get_logger().info(f'fuzyon: {self.sensors}, agirliklandirma = {self.weighting}')

    def on_diag(self, msg):
        for st in msg.status:
            if not st.name.startswith('sensor_health: '):
                continue
            key = st.name.split(': ', 1)[1]
            vals = {kv.key: kv.value for kv in st.values}
            score = 0.0 if st.level == DiagnosticStatus.STALE else float(
                vals.get('health_score', 0.0))
            self.health[key] = score

    # --- guvenilirlik -------------------------------------------------------------

    def health_of(self, s):
        return self.health.get(self.health_key[s], 1.0)    # izleyici yoksa saglikli say

    def consistency_of(self, s, now):
        q = self.d2[s]
        while q and now - q[0][0] > self.window:
            q.popleft()
        if len(q) < self.min_samples:
            return 1.0
        mean = float(np.mean([d for _, d in q]))
        return min(1.0, 2.0 / max(mean, 1e-6))

    def reliability(self, s, now):
        if self.weighting == 'fixed':
            return 1.0
        r = self.health_of(s)
        if self.weighting == 'health_consistency':
            r *= self.consistency_of(s, now)
        return r

    # --- ana dongu ------------------------------------------------------------------

    def collect(self, now, rel):
        inputs = {}
        for s in self.sensors:
            msg = self.latest.get(s)
            if msg is None or now - stamp_to_sec(msg.header.stamp) > self.input_timeout:
                continue                                   # sensor kesildi: geri donus kurali
            if rel[s] < self.min_rel:
                continue
            lst = []
            for trk in msg.tracks:
                if trk.status == Track.TENTATIVE:
                    continue
                x, P = track_state(trk)
                x, P = kf.predict(x, P, now - stamp_to_sec(trk.header.stamp), self.q_accel)
                lst.append(Input(s, trk, x, P / rel[s], P))
            inputs[s] = lst
        return inputs

    def associate(self, inputs):
        groups = []
        for s in self.sensors:
            lst = inputs.get(s, [])
            if not lst:
                continue
            if not groups:
                groups = [Group(i) for i in lst]
                continue
            cost = np.full((len(lst), len(groups)), BIG)
            for a, inp in enumerate(lst):
                for b, g in enumerate(groups):
                    d2 = kf.mahalanobis2(inp.x[:2], inp.P_raw[:2, :2], g.xg[:2], g.Pg[:2, :2])
                    if d2 < self.gate:
                        cost[a, b] = d2
            used = set()
            for a, b in zip(*linear_sum_assignment(cost)):
                if cost[a, b] < BIG:
                    groups[b].add(lst[a])
                    used.add(a)
            groups += [Group(inp) for a, inp in enumerate(lst) if a not in used]
        return groups

    def update_consistency(self, groups, now):
        """Birakip-birini-cikar: her uyeyi diger uyelerin fuzyonuyla karsilastir."""
        for g in groups:
            if len(g.members) < 2:
                continue
            for m in g.members:
                others = [o for o in g.members if o is not m]
                xo, Po, _ = kf.covariance_intersection([o.x for o in others],
                                                       [o.P_raw for o in others])
                d2 = kf.mahalanobis2(m.x[:2], m.P_raw[:2, :2], xo[:2], Po[:2, :2])
                self.d2[m.sensor].append((now, d2))

    def assign_ids(self, groups, now):
        self.prev = {k: v for k, v in self.prev.items() if now - v[2] <= self.id_memory}
        free = set(self.prev)
        ids = []
        for g in groups:
            keys = {m.key for m in g.members}
            best, best_score = None, 0
            for fid in free:
                overlap = len(keys & self.prev[fid][0])
                if overlap > best_score:
                    best, best_score = fid, overlap
            if best is None:                               # uye ortak degil: en yakin eski iz
                for fid in free:
                    d = np.linalg.norm(self.prev[fid][1][:2] - g.x[:2])
                    if d < 1.0 and (best is None or d < best_score):
                        best, best_score = fid, d
            if best is None:
                best = self.next_id
                self.next_id += 1
            free.discard(best)
            ids.append(best)
            self.prev[best] = (keys, g.x, now)
        return ids

    def step(self):
        now = self.get_clock().now().nanoseconds * 1e-9
        if now <= 0.0:
            return
        rel = {s: self.reliability(s, now) for s in self.sensors}
        groups = self.associate(self.collect(now, rel))
        self.update_consistency(groups, now)
        ids = self.assign_ids(groups, now)

        header = Header(stamp=sec_to_stamp(now), frame_id=self.frame)
        out = TrackArray(header=header, source='fused')
        for fid, g in zip(ids, groups):
            sensors = {m.sensor for m in g.members}
            cls = ''
            for s in CLASS_PRIORITY:
                c = [m.class_id for m in g.members if m.sensor == s and m.class_id]
                if c:
                    cls = c[0]
                    break
            # En az bir guvenilir sensorun hedefi gorme olasiligi
            conf = 1.0 - float(np.prod([1.0 - min(1.0, rel[s]) for s in sensors]))
            out.tracks.append(make_track(
                header, fid, 'fused', cls, Track.CONFIRMED, g.x, g.P, now, len(g.members),
                conf, sorted(m.key for m in g.members)))
        self.pub.publish(out)
        self.marker_pub.publish(MarkerArray(markers=track_markers(
            header, 'fused', out.tracks, (0.1, 1.0, 0.3, 1.0), 'F')))
        self.publish_reliability(header, now, rel)

    def publish_reliability(self, header, now, rel):
        arr = DiagnosticArray(header=header)
        for s in self.sensors:
            st = DiagnosticStatus(name=f'fusion_reliability: {s}', hardware_id=s)
            st.level = DiagnosticStatus.OK if rel[s] >= 0.5 else DiagnosticStatus.WARN
            st.message = self.weighting
            st.values = [
                KeyValue(key='health', value=f'{self.health_of(s):.2f}'),
                KeyValue(key='consistency', value=f'{self.consistency_of(s, now):.2f}'),
                KeyValue(key='reliability', value=f'{rel[s]:.2f}'),
                KeyValue(key='consistency_samples', value=str(len(self.d2[s]))),
            ]
            arr.status.append(st)
        self.rel_pub.publish(arr)


def main():
    rclpy.init()
    node = TrackFusion()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
