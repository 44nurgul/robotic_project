"""World SDF'teki <actor> yorungelerini okur ve verilen andaki konumu hesaplar.

Gazebo (gz-sim) senaryolu actor'larin pozunu ECM'e yazmiyor; PosePublisher da
actor'a baglanamiyor. Bu yuzden ground truth'u ayni waypoint'lerden biz hesapliyoruz.

Gazebo waypoint'ler arasini Catmull-Rom (Hermite) spline ile ara degerler
(gz::common::PoseAnimation + gz::math::Spline, tension = 0). Asagidaki kod ayni
kurali uygular; boylece hesapladigimiz konum, sensorlerin gordugu konumla ortusur.
"""

import math
import xml.etree.ElementTree as ET

import numpy as np


def _parse_pose(text):
    v = [float(x) for x in text.split()]
    return np.array(v[:3]), v[5]  # (x, y, z), yaw


class ActorTrajectory:
    """Tek bir actor'un (birden cok trajectory parcasi olabilir) yorungesi."""

    def __init__(self, name, waypoints, loop=True, delay_start=0.0, actor_pose=None):
        # waypoints: [(t, np.array([x, y, z]), yaw), ...], zamana gore sirali
        if len(waypoints) < 2:
            raise ValueError(f'{name}: en az 2 waypoint gerekli')
        self.name = name
        self.loop = loop
        self.delay_start = delay_start
        self.times = np.array([w[0] for w in waypoints])
        self.points = np.array([w[1] for w in waypoints])
        self.yaws = [w[2] for w in waypoints]
        self.duration = self.times[-1]
        self.tangents = self._tangents(self.points)
        # actor'un kendi <pose> etiketi (genelde sifir); yorunge buna gore kaydirilir
        self.offset, self.offset_yaw = actor_pose if actor_pose else (np.zeros(3), 0.0)

    @staticmethod
    def _tangents(p):
        # gz::math::Spline::RecalcTangents ile ayni (tension = 0)
        n = len(p)
        closed = np.allclose(p[0], p[-1])
        m = np.zeros_like(p)
        for i in range(n):
            if i == 0:
                m[i] = 0.5 * (p[1] - p[n - 2]) if closed else 0.5 * (p[1] - p[0])
            elif i == n - 1:
                m[i] = m[0] if closed else 0.5 * (p[i] - p[i - 1])
            else:
                m[i] = 0.5 * (p[i + 1] - p[i - 1])
        return m

    def _local_time(self, sim_time):
        t = sim_time - self.delay_start
        if t <= 0.0:
            return 0.0
        if self.loop:
            return math.fmod(t, self.duration)
        return min(t, self.duration)

    def position(self, sim_time):
        """Simulasyon zamaninda (s) actor'un dunya koordinatindaki (x, y, z) konumu."""
        t = self._local_time(sim_time)
        i = int(np.searchsorted(self.times, t, side='right')) - 1
        i = max(0, min(i, len(self.times) - 2))
        dt = self.times[i + 1] - self.times[i]
        s = 0.0 if dt <= 0.0 else (t - self.times[i]) / dt

        # Kubik Hermite tabanlari
        h00 = 2 * s**3 - 3 * s**2 + 1
        h10 = s**3 - 2 * s**2 + s
        h01 = -2 * s**3 + 3 * s**2
        h11 = s**3 - s**2
        p = (h00 * self.points[i] + h10 * self.tangents[i]
             + h01 * self.points[i + 1] + h11 * self.tangents[i + 1])

        c, sn = math.cos(self.offset_yaw), math.sin(self.offset_yaw)
        x = self.offset[0] + c * p[0] - sn * p[1]
        y = self.offset[1] + sn * p[0] + c * p[1]
        return np.array([x, y, self.offset[2] + p[2]])

    def velocity(self, sim_time, dt=0.02):
        """Sayisal turev ile hiz (m/s)."""
        return (self.position(sim_time + dt) - self.position(sim_time - dt)) / (2 * dt)


class StaticTarget:
    """Hareket etmeyen hedef (SDF'te <static>true</static> olan model)."""

    def __init__(self, name, pos, label):
        self.name = name
        self.pos = np.array(pos, dtype=float)
        self.label = label

    def position(self, sim_time):
        return self.pos


def load_static_targets(world_sdf_path):
    """Semantik etiketi (Label plugin) olan statik modeller hedeftir.

    Etiket 1 = insan, 2 = nesne (bbox kameranin class_id'si ile ayni).
    """
    root = ET.parse(world_sdf_path).getroot()
    targets = []
    for model in root.iter('model'):
        label = None
        for plugin in model.findall('plugin'):
            if plugin.get('name', '').endswith('systems::Label'):
                label = int(plugin.findtext('label', '0'))
        if label is None or model.findtext('static', 'false').strip() != 'true':
            continue
        pos, _ = _parse_pose(model.findtext('pose', '0 0 0 0 0 0'))
        targets.append(StaticTarget(model.get('name'), pos, label))
    return targets


def load_actors(world_sdf_path):
    """World SDF dosyasindaki tum <actor> elemanlarini ActorTrajectory listesi olarak dondurur."""
    root = ET.parse(world_sdf_path).getroot()
    actors = []
    for actor in root.iter('actor'):
        script = actor.find('script')
        if script is None:
            continue
        loop = (script.findtext('loop', 'true').strip() == 'true')
        delay = float(script.findtext('delay_start', '0'))

        # Gazebo her <trajectory> icin ayri spline kurar; basit tutmak icin
        # actor basina tek trajectory destekliyoruz.
        trajs = script.findall('trajectory')
        if len(trajs) != 1:
            raise ValueError(f"{actor.get('name')}: tam olarak 1 <trajectory> olmali")
        waypoints = []
        for wp in trajs[0].findall('waypoint'):
            pos, yaw = _parse_pose(wp.findtext('pose'))
            waypoints.append((float(wp.findtext('time')), pos, yaw))
        waypoints.sort(key=lambda w: w[0])

        pose_text = actor.findtext('pose')
        actor_pose = _parse_pose(pose_text) if pose_text else None
        actors.append(ActorTrajectory(actor.get('name'), waypoints, loop, delay, actor_pose))
    return actors
