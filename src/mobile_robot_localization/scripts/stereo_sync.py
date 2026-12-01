#!/usr/bin/env python3
"""
Stereo kamera çiftini birebir aynı zaman damgasıyla eşleyip OpenVINS'e veren node.

  camera/ir_left/image + camera/ir_right/image  ->  camera/stereo/left, camera/stereo/right

Gerçek stereo kamerada (RealSense) iki görüntü donanımla senkron, damgaları aynı.
Simde Gazebo yük altında iki kamerayı farklı anlarda render edip kare atlayabiliyor;
OpenVINS yaklaşık eşleştirmeyle 50 ms farklı kareleri çift sayınca stereo derinlik
ve ölçek bozuluyordu (97 m'de ~20 m kayma). Sadece damgası tam eşleşen çiftleri geçiriyorum.

Yalçın OLGAÇ
"""

import rclpy
from message_filters import Subscriber, TimeSynchronizer
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image


class StereoSync(Node):

    def __init__(self):
        super().__init__('stereo_sync')
        left = Subscriber(self, Image, 'camera/ir_left/image', qos_profile=qos_profile_sensor_data)
        right = Subscriber(self, Image, 'camera/ir_right/image', qos_profile=qos_profile_sensor_data)
        self.sync = TimeSynchronizer([left, right], queue_size=10)
        self.sync.registerCallback(self.on_pair)
        self.pub_left = self.create_publisher(Image, 'camera/stereo/left', 10)
        self.pub_right = self.create_publisher(Image, 'camera/stereo/right', 10)
        self.pairs = 0
        self.create_timer(10.0, self.report)

    def on_pair(self, left, right):
        self.pub_left.publish(left)
        self.pub_right.publish(right)
        self.pairs += 1

    def report(self):
        self.get_logger().info(f'son 10 s: {self.pairs / 10.0:.1f} stereo çift/s',
                               throttle_duration_sec=60.0)
        self.pairs = 0


def main():
    rclpy.init()
    node = StereoSync()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
