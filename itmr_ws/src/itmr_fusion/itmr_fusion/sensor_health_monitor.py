"""Sensor sagligi izleyici.

Her sensor topic'i icin olcer:
  - yayin hizi (Hz), son penceredeki mesaj sayisindan
  - gecikme (s) = simdiki zaman - mesajin header.stamp'i
  - son mesajdan bu yana gecen sure (s)
ve /diagnostics topic'ine diagnostic_msgs/DiagnosticArray yayinlar.

Durum kurali:
  STALE : hic mesaj yok ya da son mesaj stale_timeout'tan eski (sensor kesildi)
  ERROR : hiz < beklenen * error_rate_ratio  veya gecikme > delay_error
  WARN  : hiz < beklenen * warn_rate_ratio   veya gecikme > delay_warn
  OK    : digerleri

health_score (0..1) = min(1, hiz / beklenen) * gecikme_carpani
  gecikme_carpani: delay_warn'a kadar 1, delay_error'da 0'a dogrusal iner.
  STALE ise 0. Bu skor ileride fuzyonda sensor agirligina girdi olacak.
"""

from collections import deque

import rclpy
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rosidl_runtime_py.utilities import get_message


class SensorStats:

    def __init__(self, name, topic, msg_type, expected_rate):
        self.name = name
        self.topic = topic
        self.msg_type = msg_type
        self.expected_rate = expected_rate
        self.recv_times = deque()   # mesajin geldigi anlar (s)
        self.last_delay = None      # son mesajin gecikmesi (s)
        self.count = 0


class SensorHealthMonitor(Node):

    def __init__(self):
        super().__init__('sensor_health_monitor')
        p = self.declare_parameter
        names = p('sensors', ['lidar', 'camera', 'thermal', 'imu']).value
        self.window = p('window_sec', 2.0).value
        self.stale_timeout = p('stale_timeout_sec', 1.0).value
        self.warn_rate_ratio = p('warn_rate_ratio', 0.8).value
        self.error_rate_ratio = p('error_rate_ratio', 0.5).value
        self.delay_warn = p('delay_warn_sec', 0.2).value
        self.delay_error = p('delay_error_sec', 1.0).value
        rate = p('publish_rate', 1.0).value

        self.sensors = []
        for name in names:
            topic = p(f'{name}.topic', '').value
            type_str = p(f'{name}.type', '').value
            expected = p(f'{name}.expected_rate', 10.0).value
            if not topic or not type_str:
                self.get_logger().error(f'{name}: topic veya type parametresi eksik, atlandi')
                continue
            s = SensorStats(name, topic, type_str, expected)
            self.create_subscription(
                get_message(type_str), topic,
                lambda msg, s=s: self.on_msg(s, msg), qos_profile_sensor_data)
            self.sensors.append(s)
            self.get_logger().info(f'{name}: {topic} [{type_str}] beklenen {expected} Hz')

        self.pub = self.create_publisher(DiagnosticArray, '/diagnostics', 10)
        self.timer = self.create_timer(1.0 / rate, self.publish)

    def now_sec(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_msg(self, s, msg):
        now = self.now_sec()
        s.recv_times.append(now)
        s.count += 1
        header = getattr(msg, 'header', None)
        if header is not None:
            stamp = header.stamp.sec + header.stamp.nanosec * 1e-9
            s.last_delay = now - stamp

    def evaluate(self, s, now):
        # Pencere disinda kalan eski kayitlari at
        while s.recv_times and now - s.recv_times[0] > self.window:
            s.recv_times.popleft()

        age = now - s.recv_times[-1] if s.recv_times else None
        rate = len(s.recv_times) / self.window
        delay = s.last_delay if s.last_delay is not None else 0.0

        if s.count == 0 or age is None or age > self.stale_timeout:
            return DiagnosticStatus.STALE, 'veri yok (sensor kesildi)', rate, delay, age, 0.0

        if delay <= self.delay_warn:
            delay_factor = 1.0
        elif delay >= self.delay_error:
            delay_factor = 0.0
        else:
            delay_factor = (self.delay_error - delay) / (self.delay_error - self.delay_warn)
        score = min(1.0, rate / s.expected_rate) * delay_factor

        if rate < s.expected_rate * self.error_rate_ratio or delay > self.delay_error:
            return DiagnosticStatus.ERROR, 'hiz cok dusuk veya gecikme cok yuksek', rate, delay, age, score
        if rate < s.expected_rate * self.warn_rate_ratio or delay > self.delay_warn:
            return DiagnosticStatus.WARN, 'hiz dusuk veya gecikme yuksek', rate, delay, age, score
        return DiagnosticStatus.OK, 'OK', rate, delay, age, score

    def publish(self):
        now = self.now_sec()
        arr = DiagnosticArray()
        arr.header.stamp = self.get_clock().now().to_msg()
        for s in self.sensors:
            level, text, rate, delay, age, score = self.evaluate(s, now)
            st = DiagnosticStatus()
            st.level = level
            st.name = f'sensor_health: {s.name}'
            st.message = text
            st.hardware_id = s.topic
            st.values = [
                KeyValue(key='rate_hz', value=f'{rate:.2f}'),
                KeyValue(key='expected_rate_hz', value=f'{s.expected_rate:.2f}'),
                KeyValue(key='delay_s', value=f'{delay:.3f}'),
                KeyValue(key='last_msg_age_s', value='inf' if age is None else f'{age:.3f}'),
                KeyValue(key='health_score', value=f'{score:.2f}'),
                KeyValue(key='msg_count', value=str(s.count)),
            ]
            arr.status.append(st)
        self.pub.publish(arr)


def main():
    rclpy.init()
    node = SensorHealthMonitor()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
