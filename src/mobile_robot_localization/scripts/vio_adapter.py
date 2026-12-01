#!/usr/bin/env python3
"""
OpenVINS odometrisini EKF'nin anlayacağı hale getiren node.

  /ov_msckf/odomimu (IMU frame, "global")  ->  /odom_vio (base_footprint twist)

Sadece hız kullanılıyor; OpenVINS'in global pozu kendi başlangıç frame'inde ve
yaw'ı gözlenemez olduğu için EKF'ye verilmiyor. Kovaryans OpenVINS'in kendi
belirsizliği, inflation ile büyütülüp alt sınırla tutuluyor.

Yalçın OLGAÇ
"""

import numpy as np
import rclpy
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from nav_msgs.msg import Odometry
from rclpy.node import Node
from tf2_ros import Buffer, TransformException, TransformListener

from mobile_robot_localization.vio_bridge import (VioHealth, imu_twist_to_base,
                                                  rotate_covariance)


def quat_to_matrix(q):
    x, y, z, w = q.x, q.y, q.z, q.w
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


class VioAdapter(Node):

    def __init__(self):
        super().__init__('vio_adapter')
        self.base_frame = self.declare_parameter('base_frame', 'base_footprint').value
        self.imu_frame = self.declare_parameter('imu_frame', 'imu_link').value
        self.inflation = self.declare_parameter('covariance_inflation', 4.0).value
        self.min_lin_var = self.declare_parameter('min_linear_variance', 4e-4).value
        self.min_ang_var = self.declare_parameter('min_angular_variance', 1e-4).value
        self.health = VioHealth(
            max_speed=self.declare_parameter('max_speed', 2.0).value,
            max_jump=self.declare_parameter('max_jump', 0.5).value)

        self.R_base_imu = None
        self.r_imu_base = None
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.pub = self.create_publisher(Odometry, 'odom_vio', 20)
        self.pub_diag = self.create_publisher(DiagnosticArray, 'vio_health', 5)
        self.create_subscription(Odometry, 'ov_msckf/odomimu', self.on_odom, 50)
        self.create_timer(1.0, self.publish_diagnostics)
        self.accepted = 0
        self.rejected = 0
        self.last_ok = None

    def lookup_extrinsics(self):
        """IMU'nun base'e göre konumunu TF'den bir kez okur."""
        if self.R_base_imu is not None:
            return True
        try:
            tf = self.tf_buffer.lookup_transform(self.base_frame, self.imu_frame,
                                                 rclpy.time.Time())
        except TransformException:
            return False
        R = quat_to_matrix(tf.transform.rotation)
        t = np.array([tf.transform.translation.x, tf.transform.translation.y,
                      tf.transform.translation.z])
        self.R_base_imu = R
        # base orijininin IMU frame'indeki konumu: R^T (0 - t)
        self.r_imu_base = R.T @ (-t)
        return True

    def on_odom(self, msg):
        if not self.lookup_extrinsics():
            self.get_logger().warning('IMU -> base TF bekleniyor', throttle_duration_sec=5.0)
            return
        tw = msg.twist.twist
        v_base, w_base = imu_twist_to_base(
            [tw.linear.x, tw.linear.y, tw.linear.z], [tw.angular.x, tw.angular.y, tw.angular.z],
            self.R_base_imu, self.r_imu_base)
        cov = np.array(msg.twist.covariance).reshape(6, 6)
        lin_cov = rotate_covariance(cov[:3, :3], self.R_base_imu) * self.inflation
        ang_cov = rotate_covariance(cov[3:, 3:], self.R_base_imu) * self.inflation

        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        p = msg.pose.pose.position
        ok = self.health.update(t, [p.x, p.y, p.z], v_base, w_base,
                                [lin_cov[0, 0], lin_cov[1, 1], ang_cov[2, 2]])
        if ok != self.last_ok:
            # sadece durum değişince logla, her mesajda değil
            if ok:
                self.get_logger().info('VIO kullanılıyor')
            else:
                self.get_logger().warning(f'VIO devre dışı: {self.health.reason}')
            self.last_ok = ok
        if not ok:
            self.rejected += 1
            return
        self.accepted += 1

        out = Odometry()
        out.header.stamp = msg.header.stamp
        out.header.frame_id = 'odom_vio'
        out.child_frame_id = self.base_frame
        out.twist.twist.linear.x, out.twist.twist.linear.y, out.twist.twist.linear.z = v_base
        out.twist.twist.angular.x, out.twist.twist.angular.y, out.twist.twist.angular.z = w_base
        c = np.zeros((6, 6))
        c[:3, :3] = lin_cov
        c[3:, 3:] = ang_cov
        c[0, 0] = max(c[0, 0], self.min_lin_var)
        c[1, 1] = max(c[1, 1], self.min_lin_var)
        c[5, 5] = max(c[5, 5], self.min_ang_var)
        out.twist.covariance = c.flatten().tolist()
        out.pose.covariance[0] = out.pose.covariance[7] = out.pose.covariance[35] = 1e3
        self.pub.publish(out)

    def publish_diagnostics(self):
        st = DiagnosticStatus(name='odometry/vio', hardware_id='openvins')
        st.level = DiagnosticStatus.OK if self.health.reason == 'OK' else DiagnosticStatus.WARN
        st.message = self.health.reason
        st.values = [KeyValue(key='accepted', value=str(self.accepted)),
                     KeyValue(key='rejected', value=str(self.rejected)),
                     KeyValue(key='faults', value=str(self.health.faults))]
        arr = DiagnosticArray(status=[st])
        arr.header.stamp = self.get_clock().now().to_msg()
        self.pub_diag.publish(arr)


def main():
    rclpy.init()
    node = VioAdapter()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
