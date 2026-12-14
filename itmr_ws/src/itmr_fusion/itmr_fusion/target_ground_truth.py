"""Hareketli hedeflerin (Gazebo actor) gercek konumlarini yayinlar.

Cikislar:
  /targets/ground_truth          vision_msgs/Detection3DArray  (id = actor adi)
  /targets/ground_truth_markers  visualization_msgs/MarkerArray (RViz icin)

Bu veri sensor DEGILDIR; RMSE, IDF1, ID switch gibi metriklerin referansidir.
"""

import os

import rclpy
from ament_index_python.packages import get_package_share_directory
from rclpy.node import Node
from vision_msgs.msg import Detection3D, Detection3DArray, ObjectHypothesisWithPose
from visualization_msgs.msg import Marker, MarkerArray

from itmr_fusion.actor_trajectory import load_actors

PERSON_SIZE = (0.5, 0.5, 1.8)  # yaklasik insan kutusu (m)


class TargetGroundTruth(Node):

    def __init__(self):
        super().__init__('target_ground_truth')
        default_world = os.path.join(
            get_package_share_directory('itmr_description'), 'worlds', 'itmr_world.sdf')
        world = self.declare_parameter('world_file', default_world).value
        self.frame_id = self.declare_parameter('frame_id', 'world').value
        rate = self.declare_parameter('publish_rate', 20.0).value

        self.actors = load_actors(world)
        self.get_logger().info(
            f'{len(self.actors)} hedef yuklendi: {[a.name for a in self.actors]}')

        self.pub = self.create_publisher(Detection3DArray, '/targets/ground_truth', 10)
        self.marker_pub = self.create_publisher(MarkerArray, '/targets/ground_truth_markers', 10)
        self.timer = self.create_timer(1.0 / rate, self.publish)

    def publish(self):
        now = self.get_clock().now()
        t = now.nanoseconds * 1e-9
        msg = Detection3DArray()
        msg.header.stamp = now.to_msg()
        msg.header.frame_id = self.frame_id
        markers = MarkerArray()

        for k, actor in enumerate(self.actors):
            p = actor.position(t)

            det = Detection3D()
            det.header = msg.header
            det.id = actor.name
            det.bbox.center.position.x = float(p[0])
            det.bbox.center.position.y = float(p[1])
            det.bbox.center.position.z = PERSON_SIZE[2] / 2
            det.bbox.center.orientation.w = 1.0
            det.bbox.size.x, det.bbox.size.y, det.bbox.size.z = PERSON_SIZE
            hyp = ObjectHypothesisWithPose()
            hyp.hypothesis.class_id = 'person'
            hyp.hypothesis.score = 1.0
            hyp.pose.pose = det.bbox.center
            det.results.append(hyp)
            msg.detections.append(det)

            body = Marker()
            body.header = msg.header
            body.ns = 'gt'
            body.id = k
            body.type = Marker.CYLINDER
            body.pose = det.bbox.center
            body.scale.x, body.scale.y, body.scale.z = PERSON_SIZE
            body.color.r, body.color.g, body.color.a = 0.1, 0.9, 0.5
            markers.markers.append(body)

            label = Marker()
            label.header = msg.header
            label.ns = 'gt_label'
            label.id = k
            label.type = Marker.TEXT_VIEW_FACING
            label.pose.position.x = float(p[0])
            label.pose.position.y = float(p[1])
            label.pose.position.z = PERSON_SIZE[2] + 0.3
            label.pose.orientation.w = 1.0
            label.scale.z = 0.3
            label.color.r = label.color.g = label.color.b = label.color.a = 1.0
            label.text = actor.name
            markers.markers.append(label)

        self.pub.publish(msg)
        self.marker_pub.publish(markers)


def main():
    rclpy.init()
    node = TargetGroundTruth()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
