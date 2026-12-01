#!/usr/bin/env python3
"""
Odometri kaynaklarını Gazebo ground truth ile karşılaştırır (sadece sim).

Eski validator /odom'u (DiffDrive plugininin kendi odometrisi) referans alıyordu,
o da tekerlekten hesaplandığı için kaymayı göremiyordu. Burada referans
OdometryPublisher'ın verdiği gerçek dünya pozu (/ground_truth_odom).

Karşılaştırılanlar:
  wheel   /encoder_odometry   (odom frame, başlangıç pozuna hizalanır)
  lidar   /odom_lidar         (odom_icp frame, başlangıç pozuna hizalanır)
  vio     /ov_msckf/odomimu   (OpenVINS açıksa; IMU pozu, başlangıca hizalanır)
  local   /odometry/local     (odom frame, başlangıç pozuna hizalanır)
  global  /odometry/global    (map frame = world, hizalama yok)
  slam    /slam_pose          (map frame, ölçüm geldikçe)
  marker  /marker_pose        (map frame, marker göründükçe)

Her 10 s'de bir tablo basar, kapanışta özet ve CSV yazar.

  ros2 run mobile_robot_localization odometry_evaluator.py --ros-args -p csv:=/tmp/run1.csv

Yalçın OLGAÇ
"""

import bisect
import csv
import json
import math

import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


# ad: (topic, mesaj tipi, başlangıç pozuna hizalanacak mı)
SOURCES = {
    'wheel': ('encoder_odometry', Odometry, True),
    'lidar': ('odom_lidar', Odometry, True),
    'vio': ('ov_msckf/odomimu', Odometry, True),
    'local': ('odometry/local', Odometry, True),
    'global': ('odometry/global', Odometry, False),
    'slam': ('slam_pose', PoseWithCovarianceStamped, False),
    'marker': ('marker_pose', PoseWithCovarianceStamped, False),
}


class Evaluator(Node):
    def __init__(self):
        super().__init__('odometry_evaluator')
        self.csv_path = self.declare_parameter('csv', '').value
        self.summary_path = self.declare_parameter('summary', '').value
        self.gt_t, self.gt = [], []          # (x, y, yaw)
        self.dist = 0.0
        self.err = {k: [] for k in SOURCES}  # (t, ex, ey, eyaw)
        self.first = {}                      # kaynağın ilk pozu (hizalama için)
        self.rows = []
        self.create_subscription(Odometry, 'ground_truth_odom', self.on_gt, 50)
        for name, (topic, msg_type, _) in SOURCES.items():
            self.create_subscription(msg_type, topic,
                                     lambda m, n=name: self.on_est(n, m), 50)
        self.create_timer(10.0, self.report)

    def on_gt(self, m):
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        p = (m.pose.pose.position.x, m.pose.pose.position.y, yaw_of(m.pose.pose.orientation))
        if self.gt:
            self.dist += math.hypot(p[0] - self.gt[-1][0], p[1] - self.gt[-1][1])
        self.gt_t.append(t)
        self.gt.append(p)

    def gt_at(self, t):
        """t anındaki ground truth (doğrusal ara değer). EKF çıktıları son GT
        örneğinden birkaç ms ileride damgalanabiliyor, 50 ms'ye kadar son örneği kullanıyorum."""
        i = bisect.bisect_left(self.gt_t, t)
        if i >= len(self.gt_t) and self.gt_t and t - self.gt_t[-1] < 0.05:
            return self.gt[-1]
        if i == 0 or i >= len(self.gt_t):
            return None
        t0, t1 = self.gt_t[i - 1], self.gt_t[i]
        if t1 - t0 > 0.2:
            return None
        a = (t - t0) / (t1 - t0) if t1 > t0 else 0.0
        p0, p1 = self.gt[i - 1], self.gt[i]
        return (p0[0] + a * (p1[0] - p0[0]), p0[1] + a * (p1[1] - p0[1]),
                p0[2] + a * wrap(p1[2] - p0[2]))

    def on_est(self, name, m):
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        g = self.gt_at(t)
        if g is None:
            return
        x, y, yaw = m.pose.pose.position.x, m.pose.pose.position.y, yaw_of(m.pose.pose.orientation)
        if SOURCES[name][2]:
            # odom frame'i başlangıç pozunda: tahmini dünya frame'ine taşı
            if name not in self.first:
                self.first[name] = (g, (x, y, yaw))
            g0, e0 = self.first[name]
            # T_world_odom = T_world_base0 * T_odom_base0^-1
            dyaw = g0[2] - e0[2]
            c, s = math.cos(dyaw), math.sin(dyaw)
            tx = g0[0] - (c * e0[0] - s * e0[1])
            ty = g0[1] - (s * e0[0] + c * e0[1])
            x, y, yaw = c * x - s * y + tx, s * x + c * y + ty, yaw + dyaw
        ex, ey, eyaw = x - g[0], y - g[1], wrap(yaw - g[2])
        self.err[name].append((t, ex, ey, eyaw))
        self.rows.append((f'{t:.3f}', name, f'{g[0]:.4f}', f'{g[1]:.4f}', f'{g[2]:.5f}',
                          f'{x:.4f}', f'{y:.4f}', f'{yaw:.5f}', f'{self.dist:.3f}'))

    def stats(self):
        out = {}
        for name, e in self.err.items():
            if not e:
                continue
            pe = [math.hypot(a[1], a[2]) for a in e]
            ye = [abs(a[3]) for a in e]
            out[name] = {
                'n': len(e),
                'rmse_m': math.sqrt(sum(v * v for v in pe) / len(pe)),
                'max_m': max(pe),
                'final_m': pe[-1],
                'yaw_rmse_deg': math.degrees(math.sqrt(sum(v * v for v in ye) / len(ye))),
                'final_yaw_deg': math.degrees(e[-1][3]),
                'drift_pct': 100.0 * pe[-1] / self.dist if self.dist > 1.0 else float('nan'),
            }
        return out

    def report(self):
        st = self.stats()
        if not st:
            self.get_logger().info('veri bekleniyor (/ground_truth_odom var mı?)')
            return
        lines = [f'yol: {self.dist:.1f} m',
                 f'{"kaynak":8s} {"RMSE[m]":>8s} {"max[m]":>8s} {"son[m]":>8s} '
                 f'{"yaw RMSE[°]":>11s} {"son yaw[°]":>10s} {"drift[%]":>8s}']
        for k in SOURCES:
            if k in st:
                s = st[k]
                lines.append(f'{k:8s} {s["rmse_m"]:8.3f} {s["max_m"]:8.3f} {s["final_m"]:8.3f} '
                             f'{s["yaw_rmse_deg"]:11.2f} {s["final_yaw_deg"]:10.2f} '
                             f'{s["drift_pct"]:8.2f}')
        self.get_logger().info('\n' + '\n'.join(lines))

    def finish(self):
        self.report()
        if self.csv_path:
            with open(self.csv_path, 'w', newline='') as f:
                w = csv.writer(f)
                w.writerow(['t', 'source', 'gt_x', 'gt_y', 'gt_yaw', 'x', 'y', 'yaw', 'dist'])
                w.writerows(self.rows)
        if self.summary_path:
            with open(self.summary_path, 'w') as f:
                json.dump({'distance_m': self.dist, 'sources': self.stats()}, f, indent=2)


def main():
    rclpy.init()
    node = Evaluator()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.finish()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
