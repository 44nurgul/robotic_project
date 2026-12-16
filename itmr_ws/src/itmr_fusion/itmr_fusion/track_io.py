"""itmr_msgs/Track <-> numpy donusumleri ve RViz marker'lari."""

import copy
import math

import numpy as np
from rclpy.time import Time
from visualization_msgs.msg import Marker

from itmr_msgs.msg import Track


def stamp_to_sec(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


def sec_to_stamp(t):
    return Time(nanoseconds=int(t * 1e9)).to_msg()


def track_state(trk):
    return np.array(trk.state), np.array(trk.covariance).reshape(4, 4)


def make_track(header, tid, source, class_id, status, x, P, last_update, hits, confidence,
               members=()):
    trk = Track()
    trk.header = header
    trk.id = int(tid)
    trk.source = source
    trk.class_id = class_id
    trk.status = status
    trk.state = [float(v) for v in x]
    trk.covariance = [float(v) for v in P.reshape(-1)]
    trk.last_update = sec_to_stamp(last_update)
    trk.hits = int(hits)
    trk.confidence = float(confidence)
    trk.members = list(members)
    return trk


def track_markers(header, ns, tracks, color, label_prefix=''):
    """Her iz icin: konum kuresi, 2-sigma kovaryans elipsi ve kimlik etiketi."""
    markers = []
    clear = Marker()
    clear.header = header
    clear.ns = ns
    clear.action = Marker.DELETEALL
    markers.append(clear)
    for k, trk in enumerate(tracks):
        x, P = track_state(trk)
        base = Marker()
        base.header = header
        base.ns = ns
        base.pose.position.x, base.pose.position.y = float(x[0]), float(x[1])
        base.pose.orientation.w = 1.0
        base.color.r, base.color.g, base.color.b, base.color.a = color

        dot = _copy(base, 3 * k, Marker.SPHERE)
        dot.scale.x = dot.scale.y = dot.scale.z = 0.2
        markers.append(dot)

        # Elips: kovaryansin ozvektorleri eksen, 2*sigma yaricap
        vals, vecs = np.linalg.eigh(P[:2, :2])
        yaw = math.atan2(vecs[1, 1], vecs[0, 1])
        ell = _copy(base, 3 * k + 1, Marker.CYLINDER)
        ell.pose.orientation.z, ell.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        ell.scale.x = 4 * math.sqrt(max(vals[1], 1e-6))
        ell.scale.y = 4 * math.sqrt(max(vals[0], 1e-6))
        ell.scale.z = 0.02
        ell.color.a = 0.35
        markers.append(ell)

        txt = _copy(base, 3 * k + 2, Marker.TEXT_VIEW_FACING)
        txt.pose.position.z = 0.6
        txt.scale.z = 0.25
        txt.text = f'{label_prefix}{trk.id}' + (f' {trk.class_id}' if trk.class_id else '')
        markers.append(txt)
    return markers


def _copy(base, mid, mtype):
    m = Marker()
    m.header = base.header
    m.ns = base.ns
    m.id = mid
    m.type = mtype
    m.action = Marker.ADD
    m.pose = copy.deepcopy(base.pose)
    m.color = copy.deepcopy(base.color)
    return m
