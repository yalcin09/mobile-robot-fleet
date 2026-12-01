#!/usr/bin/env python3
"""
Simde robotu sabit bir rotada sürer, odometri testlerini tekrarlanabilir yapmak için.
Kontrol için ground truth kullanıyor, yani sadece simülasyonda anlamlı.

Fabrika rotası (varsayılan): (0,0) -> (22,0) -> (22,-2.5) -> (2,-2.5) -> (2,0) -> (0,0)
  - y=0 hattında x=8..10 arası yağlı zemin var (kayma testi)
  - (22,0) ve (2,-2.5) noktalarında yük alma/bırakma gibi birkaç saniye bekliyor
    (bu duruşlar gyro bias kalibrasyonunu da tetikliyor)

  ros2 run mobile_robot_localization sim_route_driver.py --ros-args -p laps:=2

Yalçın OLGAÇ
"""

import math

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node

FACTORY_ROUTE = [  # x, y, bekleme [s]
    (22.0, 0.0, 4.0),
    (22.0, -2.5, 0.0),
    (2.0, -2.5, 4.0),
    (2.0, 0.0, 0.0),
    (0.0, 0.0, 3.0),
]


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


class RouteDriver(Node):
    def __init__(self):
        super().__init__('sim_route_driver')
        self.laps = self.declare_parameter('laps', 1).value
        self.v_max = self.declare_parameter('speed', 0.7).value
        self.w_max = self.declare_parameter('turn_speed', 0.6).value
        self.start_delay = self.declare_parameter('start_delay', 5.0).value
        self.route = FACTORY_ROUTE
        self.pose = None
        self.idx = 0
        self.lap = 0
        self.state = 'wait_start'
        self.t_state = None
        self.pub = self.create_publisher(Twist, 'cmd_vel', 10)
        self.create_subscription(Odometry, 'ground_truth_odom', self.on_gt, 10)
        self.create_timer(0.05, self.step)

    def on_gt(self, m):
        q = m.pose.pose.orientation
        self.pose = (m.pose.pose.position.x, m.pose.pose.position.y,
                     math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)))

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def set_state(self, s):
        self.state = s
        self.t_state = self.now()

    def step(self):
        if self.pose is None:
            return
        if self.t_state is None:
            self.t_state = self.now()
        cmd = Twist()
        x, y, yaw = self.pose
        gx, gy, wait = self.route[self.idx]
        dx, dy = gx - x, gy - y
        dist = math.hypot(dx, dy)
        heading_err = wrap(math.atan2(dy, dx) - yaw)

        if self.state == 'wait_start':
            if self.now() - self.t_state > self.start_delay:
                self.set_state('rotate')
        elif self.state == 'rotate':
            if abs(heading_err) < 0.03:
                self.set_state('drive')
            else:
                cmd.angular.z = max(-self.w_max, min(self.w_max, 1.5 * heading_err))
        elif self.state == 'drive':
            if dist < 0.08:
                self.set_state('dwell')
            else:
                # hedefe yaklaşırken yavaşla
                cmd.linear.x = min(self.v_max, 0.6 * dist + 0.05)
                cmd.angular.z = max(-self.w_max, min(self.w_max, 2.0 * heading_err))
                if abs(heading_err) > 0.5:
                    self.set_state('rotate')
        elif self.state == 'dwell':
            if self.now() - self.t_state >= wait:
                self.idx += 1
                if self.idx >= len(self.route):
                    self.idx = 0
                    self.lap += 1
                    self.get_logger().info(f'tur {self.lap}/{self.laps} tamam')
                    if self.lap >= self.laps:
                        self.set_state('done')
                        self.pub.publish(Twist())
                        return
                self.set_state('rotate')
        elif self.state == 'done':
            self.pub.publish(Twist())
            if self.now() - self.t_state > 3.0:
                raise SystemExit
            return
        self.pub.publish(cmd)


def main():
    rclpy.init()
    node = RouteDriver()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, SystemExit):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
