#!/usr/bin/env python3
"""
Global EKF için yeniden lokalizasyon koruması.

marker_pose ölçümlerini global EKF pozuyla karşılaştırıyor; EKF tutarlı marker
ölçümlerini üst üste reddediyorsa (bkz. relocalization.py) EKF'yi marker
pozuna sıfırlıyor (robot_localization set_pose).

Yalçın OLGAÇ
"""

import math

import numpy as np
import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node

from mobile_robot_localization.relocalization import RelocalizationGuard


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def cov3(c):
    """6x6 satır-öncelikli kovaryanstan [x y yaw] alt matrisi."""
    idx = (0, 1, 5)
    return np.array([[c[i * 6 + j] for j in idx] for i in idx])


class PoseGuard(Node):

    def __init__(self):
        super().__init__('pose_guard')
        self.guard = RelocalizationGuard(gate=self.declare_parameter('gate', 5.0).value)
        self.est = None
        self.create_subscription(Odometry, 'odometry/global', self.on_est, 20)
        self.create_subscription(PoseWithCovarianceStamped, 'marker_pose', self.on_marker, 10)
        self.pub = self.create_publisher(PoseWithCovarianceStamped, 'ekf_global/set_pose', 5)
        self.resets = 0

    def on_est(self, msg):
        self.est = msg

    def on_marker(self, msg):
        if self.est is None:
            return
        e = self.est.pose.pose
        est = (e.position.x, e.position.y, yaw_of(e.orientation))
        m = msg.pose.pose
        meas = (m.position.x, m.position.y, yaw_of(m.orientation))
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        pose = self.guard.check(t, est, cov3(self.est.pose.covariance), meas,
                                cov3(msg.pose.covariance))
        if pose is None:
            return
        self.resets += 1
        self.get_logger().warning(
            f'yeniden lokalizasyon #{self.resets}: EKF ({est[0]:.2f}, {est[1]:.2f}, '
            f'{math.degrees(est[2]):.0f}°) -> marker ({pose[0]:.2f}, {pose[1]:.2f}, '
            f'{math.degrees(pose[2]):.0f}°)')
        out = PoseWithCovarianceStamped()
        out.header = msg.header
        out.pose.pose.position.x, out.pose.pose.position.y = pose[0], pose[1]
        out.pose.pose.orientation.z = math.sin(pose[2] / 2)
        out.pose.pose.orientation.w = math.cos(pose[2] / 2)
        out.pose.covariance = list(msg.pose.covariance)
        self.pub.publish(out)


def main():
    rclpy.init()
    node = PoseGuard()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
