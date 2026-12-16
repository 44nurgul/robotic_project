"""Termal tespitci: /thermal/image_raw -> /detections/thermal

Termal goruntu mono16; piksel * resolution = sicaklik (K).
  1. Sicak (T > hot_min_k) ve soguk (T < cold_max_k) pikseller maske olur.
  2. Bagli bilesenler (OpenCV) ile bloblar bulunur; kucukler atilir.
  3. Blobun yatay merkezi aciyi, alt kenari zemin noktasini (konumu) verir.
Arka plan (zemin 295 K, duvarlar 290 K) iki esigin arasinda kalir.
Termal goruntu ~2.6 K adimlarla nicelendigi icin 310 K'lik insan 311 K okunur.
"""

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from vision_msgs.msg import Detection3DArray

from itmr_detection.common import WORLD, PinholeGround, TfHelper, make_detection


class ThermalDetector(Node):

    def __init__(self):
        super().__init__('thermal_detector')
        p = self.declare_parameter
        self.resolution = p('resolution', 0.01).value     # thermal_camera.xacro ile ayni
        self.hot_min = p('hot_min_k', 309.5).value
        self.cold_max = p('cold_max_k', 285.0).value
        self.min_area = p('min_area_px', 20).value
        width = p('image_width', 320).value
        height = p('image_height', 240).value
        hfov = p('horizontal_fov', 1.047).value
        self.sigma_u = p('sigma_u_px', 1.5).value
        self.sigma_v = p('sigma_v_px', 2.0).value
        self.center_offset = p('center_offset', 0.2).value
        self.max_range = p('max_range', 15.0).value

        self.cam = PinholeGround(width, height, hfov)
        self.tf = TfHelper(self)
        self.pub = self.create_publisher(Detection3DArray, '/detections/thermal', 10)
        self.create_subscription(Image, '/thermal/image_raw', self.on_image,
                                 qos_profile_sensor_data)

    def blobs(self, mask):
        n, _, stats, cent = cv2.connectedComponentsWithStats(mask.astype(np.uint8))
        for i in range(1, n):
            x, y, w, h, area = stats[i]
            if area >= self.min_area:
                yield cent[i][0], y + h, h

    def on_image(self, msg):
        pose = self.tf.lookup(msg.header.frame_id, msg.header.stamp)
        if pose is None:
            return
        R, t = pose
        temp = np.frombuffer(bytes(msg.data), dtype=np.uint16).reshape(
            msg.height, msg.width) * self.resolution

        out = Detection3DArray()
        out.header.stamp = msg.header.stamp
        out.header.frame_id = WORLD
        for mask, cls in ((temp > self.hot_min, 'hot'), (temp < self.cold_max, 'cold')):
            for u, v_bottom, _ in self.blobs(mask):
                if v_bottom >= msg.height - 1:        # taban goruntu disinda
                    continue
                m = self.cam.measure(u, float(v_bottom), R, t, self.sigma_u, self.sigma_v,
                                     self.center_offset, self.max_range)
                if m is not None:
                    out.detections.append(make_detection(out.header, m[0], m[1], cls, 1.0))
        self.pub.publish(out)


def main():
    rclpy.init()
    node = ThermalDetector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
