"""Kamera tespitcisi: /camera/bbox (bounding box kamera) -> /detections/camera

Gazebo'nun bounding box kamerasi etiketli nesnelerin goruntudeki kutularini verir.
Her kutu icin:
  - aci  : kutunun yatay merkezinden (u)
  - konum: kutunun alt kenarinin (v_bottom) zeminle kesistigi nokta
Kutu goruntunun alt kenarina degiyorsa nesnenin tabani gorunmuyor demektir;
konum hesaplanamaz, atlanir.
"""

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from vision_msgs.msg import Detection2DArray, Detection3DArray

from itmr_detection.common import WORLD, PinholeGround, TfHelper, make_detection


class CameraDetector(Node):

    def __init__(self):
        super().__init__('camera_detector')
        p = self.declare_parameter
        # bbox kamera mesajinin frame_id'si Gazebo'nun kendi adi; dogru cerceve burada
        self.frame = p('frame_id', 'camera_optical_frame').value
        width = p('image_width', 640).value
        height = p('image_height', 360).value
        hfov = p('horizontal_fov', 1.15).value
        self.sigma_u = p('sigma_u_px', 2.0).value
        self.sigma_v = p('sigma_v_px', 3.0).value
        self.center_offset = p('center_offset', 0.2).value
        self.max_range = p('max_range', 15.0).value
        self.min_size = p('min_size_px', 4.0).value
        self.classes = {'1': 'person', '2': 'object'}

        self.cam = PinholeGround(width, height, hfov)
        self.tf = TfHelper(self)
        self.pub = self.create_publisher(Detection3DArray, '/detections/camera', 10)
        self.create_subscription(Detection2DArray, '/camera/bbox', self.on_boxes,
                                 qos_profile_sensor_data)

    def on_boxes(self, msg):
        pose = self.tf.lookup(self.frame, msg.header.stamp)
        if pose is None:
            return
        R, t = pose
        out = Detection3DArray()
        out.header.stamp = msg.header.stamp
        out.header.frame_id = WORLD
        for d in msg.detections:
            if d.bbox.size_x < self.min_size or d.bbox.size_y < self.min_size:
                continue
            u = d.bbox.center.position.x
            v_bottom = d.bbox.center.position.y + d.bbox.size_y / 2.0
            if v_bottom >= self.cam.height - 2:
                continue
            m = self.cam.measure(u, v_bottom, R, t, self.sigma_u, self.sigma_v,
                                 self.center_offset, self.max_range)
            if m is None:
                continue
            label = d.results[0].hypothesis.class_id if d.results else ''
            out.detections.append(make_detection(
                out.header, m[0], m[1], self.classes.get(label, ''), 1.0))
        self.pub.publish(out)


def main():
    rclpy.init()
    node = CameraDetector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
