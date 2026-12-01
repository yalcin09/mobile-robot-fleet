#!/usr/bin/env python3
"""
Gazebo saatini seyrelterek /clock'a aktarır.

Gazebo her fizik adımında (4 ms -> 250 Hz) saat yayınlıyor. Tek robotta sorun
değil ama filoda /clock'a ~110 süreç abone; saniyede on binlerce mesaj DDS'i
boğuyor, saati geç alan süreçlerin zamanlayıcıları duruyordu. Burada saat
ham konudan (/gz_clock) alınıp en fazla `rate` Hz ile yayınlanıyor.

Sensör mesajlarının zaman damgaları Gazebo'dan geliyor, saatin seyrekleşmesi
onları etkilemiyor; sadece düğüm zamanlayıcılarının çözünürlüğü 1/rate oluyor.

Yalçın OLGAÇ
"""

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rosgraph_msgs.msg import Clock


class ClockRelay(Node):

    def __init__(self):
        super().__init__('clock_relay')
        rate = self.declare_parameter('rate', 100.0).value
        self.period_ns = int(1e9 / rate)
        self.last_ns = None
        self.pub = self.create_publisher(Clock, '/clock', QoSProfile(depth=1))
        self.create_subscription(Clock, '/gz_clock', self.on_clock,
                                 QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))

    def on_clock(self, msg):
        now = msg.clock.sec * 1_000_000_000 + msg.clock.nanosec
        # sim sıfırlanırsa (zaman geri giderse) hemen aktar
        if self.last_ns is None or now < self.last_ns or now - self.last_ns >= self.period_ns:
            self.last_ns = now
            self.pub.publish(msg)


def main():
    rclpy.init()
    node = ClockRelay()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
