#!/usr/bin/env python3
"""
Tekerlek odometrisi ve IMU'yu EKF'ye vermeden önce ön işleyen node.

robot_localization jiroskop bias'ını kestiremiyor, tekerlek kaydığında da bunu
anlayamıyor; ne kovaryans verirsen ona güveniyor. Bu node:
  - duruşta gyro bias'ını kalibre edip /imu/corrected'da çıkarıyor
  - tekerlek kaymasını gyro ve lidar ile karşılaştırıp yakalıyor
  - /wheel/odometry kovaryansını duruma göre ayarlıyor
  - lidar taramasından robotun kendi gövdesine çarpan ışınları temizleyip /scan_clean
    yayınlıyor: lidar kabuğun içinde kaldığından taramanın yarısı gövdeydi; robotla
    birlikte hareket eden bu noktalar ICP'yi "hareket yok"a çekiyordu
  - sabit harita verilmişse temiz taramayı haritaya oturtup /map_pose (mutlak konum)
    yayınlıyor; global EKF marker görmediği yerlerde de konumunu tutuyor
  - tekerlek-lidar çelişkisinde tekerlekler jiroskopla tutarlıysa lidarı şüpheli sayıyor
  - lidar taraması ileri yönde dejenereyse (dümdüz koridor) ICP'nin ileri hızını
    düşük güvenle /odom_lidar/checked'e veriyor; o sırada tekerleği lidar ile
    karşılaştırıp "kayıyor" demiyor. Koridorda hareketi enkoder + IMU taşıyor.

Hesapların kendisi mobile_robot_localization paketindeki modüllerde
(motion_state, gyro_bias, slip_detector), burada sadece ROS bağlantısı var.

Girdiler : /encoder_odometry, /imu, /odom_lidar ve /scan (opsiyonel)
Çıktılar : /wheel/odometry, /imu/corrected, /odom_lidar/checked, /wheel_slip, /odom_health

Yalçın OLGAÇ
"""

import math

import numpy as np
import rclpy
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import PoseWithCovarianceStamped
from sensor_msgs.msg import Imu, LaserScan
from std_msgs.msg import Bool

from mobile_robot_localization.gyro_bias import GyroBiasEstimator
from mobile_robot_localization.map_matcher import MapMatcher
from mobile_robot_localization.motion_state import StationaryDetector
from mobile_robot_localization.scan_geometry import DegeneracyCheck
from mobile_robot_localization.slip_detector import SlipDetector, shape_wheel_covariance


def stamp_to_sec(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


class OdomPreprocessor(Node):

    def __init__(self):
        super().__init__('odom_preprocessor')
        self._declare_and_build()

        self.last_imu_t = None
        self.gyro_w = 0.0          # alçak geçirilmiş, bias düzeltilmiş gyro
        self.lidar_v = None
        self.lidar_t = None
        self.lidar_ok = False
        self.lidar_suspect_t = -1e9    # lidar en son ne zaman tekerlekle çelişti
        self.latest_t = 0.0

        self.pub_wheel = self.create_publisher(Odometry, 'wheel/odometry', 20)
        self.pub_imu = self.create_publisher(Imu, 'imu/corrected', 50)
        self.pub_slip = self.create_publisher(Bool, 'wheel_slip', 10)
        self.pub_diag = self.create_publisher(DiagnosticArray, 'odom_health', 5)
        self.pub_lidar = self.create_publisher(Odometry, 'odom_lidar/checked', 10)
        self.pub_scan = self.create_publisher(LaserScan, 'scan_clean', qos_profile_sensor_data)
        self.matcher = None
        self.global_hist = []             # (t, x, y, yaw) global EKF
        self.last_match = 0.0
        if self.static_map:
            self.matcher = MapMatcher.from_file(self.static_map)
            self.pub_map_pose = self.create_publisher(PoseWithCovarianceStamped, 'map_pose', 5)
            self.create_subscription(Odometry, 'odometry/global', self.on_global, 10)
            self.get_logger().info(f'harita eşleştirme açık: {self.static_map}')
        self.degeneracy = DegeneracyCheck()

        self.create_subscription(Odometry, 'encoder_odometry', self.on_wheel, 20)
        self.create_subscription(Imu, 'imu', self.on_imu, qos_profile_sensor_data)
        if self.use_lidar:
            self.create_subscription(Odometry, 'odom_lidar', self.on_lidar, 10)
            self.create_subscription(LaserScan, 'scan', self.on_scan, qos_profile_sensor_data)
        self.create_timer(1.0, self.publish_diagnostics)

    def _declare_and_build(self):
        """Parametreleri okuyup hesap modüllerini kurar."""
        p = lambda name, default: self.declare_parameter(name, default).value  # noqa: E731
        self.stationary = StationaryDetector(
            linear_threshold=p('still_linear_threshold', 0.003),
            angular_threshold=p('still_angular_threshold', 0.003),
            still_time=p('still_time', 0.8))
        self.bias = GyroBiasEstimator(
            initial_std=p('bias_initial_std', 0.01),
            random_walk=p('bias_random_walk', 2e-4),
            noise_std=p('gyro_noise_std', 0.004),
            slow_tau=p('bias_time_constant', 4.0),
            max_learn_rate=p('max_bias_learning_rate', 0.05))
        self.slip = SlipDetector(
            angular_abs=p('slip_angular_abs', 0.04),
            angular_rel=p('slip_angular_rel', 0.15),
            linear_abs=p('slip_linear_abs', 0.06),
            linear_rel=p('slip_linear_rel', 0.20),
            confirm_time=p('slip_confirm_time', 0.15),
            hold_time=p('slip_hold_time', 0.5))
        self.slip_inflation = p('slip_covariance_inflation', 400.0)
        self.imu_frame = p('imu_frame', '')
        self.use_lidar = p('use_lidar_check', True)
        self.lidar_max_age = p('lidar_max_age', 0.3)
        self.lidar_max_var = p('lidar_max_twist_variance', 0.01)
        # dejenere taramada ICP ileri hız varyansı: σ = 1 m/s, EKF tekerleğe dayanır
        self.degenerate_var = p('degenerate_twist_variance', 1.0)
        # Varsayılan kapalı: koridorda lidarın "hız 0" demesinin asıl sebebi gövde
        # ışınlarıydı (artık temizleniyor). Açıkken yağlı zeminde iki tekerlek birlikte
        # kayınca jiroskop tutarsızlık görmüyor, yerel EKF kayan tekerleği izliyordu
        # (48 m'de %5 sapma). Dümdüz koridora karşı dejenerelik kontrolü yeterli.
        self.trust_wheels_on_conflict = p('trust_wheels_on_conflict', False)
        # lidarın robot merkezine göre konumu
        self.lidar_x = p('lidar_x', 0.71)
        # gövde kutusu: önde kabuğun 1 cm önü, arkada ve yanlarda 4-5 cm pay
        self.body_box = (p('body_front', 0.79), p('body_rear', 0.83), p('body_side', 0.52))
        self.static_map = p('static_map', '')
        self.match_period = 1.0 / p('map_match_rate', 2.0)
        self.lidar_suspect_hold = p('lidar_suspect_hold', 1.0)     # s

    def on_imu(self, msg):
        """Bias kestirimini günceller ve düzeltilmiş IMU'yu yayınlar."""
        t = stamp_to_sec(msg.header.stamp)
        dt = 0.0 if self.last_imu_t is None else min(0.1, max(0.0, t - self.last_imu_t))
        self.last_imu_t = t
        self.latest_t = max(self.latest_t, t)

        wz = msg.angular_velocity.z
        was_calibrated = self.bias.calibrated
        self.bias.predict(dt)
        self.bias.update(wz, dt, self.stationary.stationary)
        if self.bias.calibrated and not was_calibrated:
            self.get_logger().info(f'gyro bias kalibre edildi: {self.bias.bias:+.5f} rad/s')

        wc = self.bias.corrected(wz)
        self.gyro_w += 0.3 * (wc - self.gyro_w)
        self.pub_imu.publish(self._corrected_imu(msg, wc))

    def _corrected_imu(self, msg, wc):
        """Bias'ı çıkarılmış, kovaryansı gerçekçi IMU mesajı kurar."""
        out = Imu()
        out.header = msg.header
        if self.imu_frame:
            out.header.frame_id = self.imu_frame
        out.orientation = msg.orientation
        out.orientation_covariance = [-1.0] + [0.0] * 8   # orientation kullanılmıyor
        out.angular_velocity = msg.angular_velocity
        if self.stationary.stationary:
            out.angular_velocity.z = 0.0                  # duruyoruz, dönmediğimiz kesin
            var = 1e-6
        else:
            out.angular_velocity.z = wc
            var = self.bias.measurement_variance()
        out.angular_velocity_covariance = [var, 0.0, 0.0, 0.0, var, 0.0, 0.0, 0.0, var]
        out.linear_acceleration = msg.linear_acceleration
        out.linear_acceleration_covariance = [0.05, 0.0, 0.0, 0.0, 0.05, 0.0, 0.0, 0.0, 0.05]
        return out

    def on_scan(self, msg):
        """Gövde ışınlarını temizle, temiz taramayı yayınla, dejenereliği güncelle."""
        r = np.asarray(msg.ranges, dtype=np.float32)
        a = msg.angle_min + np.arange(len(r), dtype=np.float32) * msg.angle_increment
        bx = self.lidar_x + r * np.cos(a)                   # robot (base) çerçevesinde
        by = r * np.sin(a)
        body = (bx > -self.body_box[1]) & (bx < self.body_box[0]) & (np.abs(by) < self.body_box[2])
        r[body] = np.inf
        clean = LaserScan()
        clean.header = msg.header
        clean.angle_min, clean.angle_max = msg.angle_min, msg.angle_max
        clean.angle_increment, clean.time_increment = msg.angle_increment, msg.time_increment
        clean.scan_time, clean.range_min, clean.range_max = msg.scan_time, msg.range_min, msg.range_max
        clean.ranges = r.tolist()
        clean.intensities = msg.intensities
        self.pub_scan.publish(clean)
        was = self.degeneracy.degenerate
        self.degeneracy.update(clean.ranges, msg.angle_min, msg.angle_increment)
        if self.matcher is not None:
            ok = np.isfinite(r) & (r > 0.15) & (r < 12.0)
            self.map_match(stamp_to_sec(msg.header.stamp), msg.header.stamp,
                           np.column_stack([bx[ok], by[ok]]))
        if self.degeneracy.degenerate != was:
            self.get_logger().info(
                'lidar ileri yönde dejenere (koridor): hareket enkoder + IMU ile'
                if self.degeneracy.degenerate else 'lidar ileri yönde tekrar bilgili')

    def on_global(self, msg):
        p = msg.pose.pose
        yaw = math.atan2(2.0 * (p.orientation.w * p.orientation.z + p.orientation.x * p.orientation.y),
                         1.0 - 2.0 * (p.orientation.y ** 2 + p.orientation.z ** 2))
        self.global_hist.append((stamp_to_sec(msg.header.stamp), p.position.x, p.position.y, yaw))
        del self.global_hist[:-100]

    def map_match(self, t, stamp, points):
        """Taramayı sabit haritaya oturt, mutlak konum ölçümü olarak yayınla."""
        if t - self.last_match < self.match_period or not self.global_hist:
            return
        ref = min(self.global_hist, key=lambda h: abs(h[0] - t))
        if abs(ref[0] - t) > 0.2:
            return
        self.last_match = t
        out = self.matcher.match(points, ref[1:])
        if out is None:
            return
        (x, y, yaw), cov, _ = out
        msg = PoseWithCovarianceStamped()
        msg.header.stamp = stamp
        msg.header.frame_id = 'map'
        msg.pose.pose.position.x, msg.pose.pose.position.y = x, y
        msg.pose.pose.orientation.z, msg.pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        c = [0.0] * 36
        idx = (0, 1, 5)
        for i in range(3):
            for j in range(3):
                c[idx[i] * 6 + idx[j]] = float(cov[i, j])
        c[14] = c[21] = c[28] = 1e-6            # z, roll, pitch kullanılmıyor
        msg.pose.covariance = c
        self.pub_map_pose.publish(msg)

    def on_lidar(self, msg):
        """
        ICP odometrisinin hızını saklar (takip kaybında, büyük kovaryansta kullanmaz)
        ve EKF'ye /odom_lidar/checked olarak aktarır. Tarama ileri yönde dejenereyse
        ileri hız varyansı büyütülüyor: ICP o yönde hareketi göremiyor.
        """
        var = msg.twist.covariance[0]
        t = stamp_to_sec(msg.header.stamp)
        suspect = t - self.lidar_suspect_t < self.lidar_suspect_hold
        degenerate = self.degeneracy.degenerate or suspect
        self.lidar_ok = var < self.lidar_max_var and not self.degeneracy.degenerate
        if self.lidar_ok:
            self.lidar_v = msg.twist.twist.linear.x
            self.lidar_t = stamp_to_sec(msg.header.stamp)
        if degenerate:
            cov = list(msg.twist.covariance)
            cov[0] = max(cov[0], self.degenerate_var)
            msg.twist.covariance = cov
        self.pub_lidar.publish(msg)

    def on_wheel(self, msg):
        """Duruş ve kayma durumuna göre tekerlek kovaryansını ayarlayıp yayınlar."""
        t = stamp_to_sec(msg.header.stamp)
        self.latest_t = max(self.latest_t, t)
        v = msg.twist.twist.linear.x
        w = msg.twist.twist.angular.z

        stationary = self.stationary.update(t, v, w)
        self.slip.update_wheel(v, w)
        if self.last_imu_t is not None and abs(t - self.last_imu_t) < 0.2:
            self.slip.check_angular(t, self.gyro_w)
        if self.lidar_ok and self.lidar_t is not None and t - self.lidar_t < self.lidar_max_age:
            self.slip.check_linear(t, self.lidar_v)
        slip_ang, slip_lin = self.slip.state(t)
        # Hakem: tekerlek ile lidar ileri hızda çelişiyor ama tekerleklerin açısal hızı
        # jiroskopla tutarlı. Gerçek kaymada (tek tekerlek boşta, itme) açısal tutarlılık
        # da bozulur; emniyet alanı robotu engele dayatmadığı için düz seyirde tekerlek
        # kayması beklenmiyor. Bu durumda hatalı olan lidar (koridor ağzında ICP "hız 0"
        # deyip 6 m boyunca konumu donduruyordu): tekerleğe güven, lidarı şüpheli say.
        if slip_lin and not slip_ang and self.trust_wheels_on_conflict:
            self.lidar_suspect_t = t
            slip_lin = False

        out = Odometry()
        out.header = msg.header
        out.child_frame_id = msg.child_frame_id
        out.pose = msg.pose
        out.twist = msg.twist
        out.twist.covariance = shape_wheel_covariance(
            msg.twist.covariance, stationary, slip_ang, slip_lin, self.slip_inflation)
        self.pub_wheel.publish(out)
        self.pub_slip.publish(Bool(data=bool(slip_ang or slip_lin)))

    def publish_diagnostics(self):
        """Saniyede bir sağlık durumu (rqt_robot_monitor ile izlenebilir)."""
        slip_ang, slip_lin = self.slip.state(self.latest_t)
        st = DiagnosticStatus(name='odometry/preprocessor', hardware_id='wheel+imu+lidar')
        if slip_ang or slip_lin:
            st.level = DiagnosticStatus.WARN
            st.message = 'tekerlek kayması (' + ', '.join(
                n for n, on in (('açısal', slip_ang), ('doğrusal', slip_lin)) if on) + ')'
        elif not self.bias.calibrated:
            st.level = DiagnosticStatus.WARN
            st.message = 'gyro bias henüz kalibre değil, robotu birkaç saniye durdur'
        else:
            st.level = DiagnosticStatus.OK
            st.message = 'OK'
        st.values = [
            KeyValue(key='gyro_bias_z', value=f'{self.bias.bias:+.6f}'),
            KeyValue(key='gyro_bias_std', value=f'{self.bias.std:.6f}'),
            KeyValue(key='stationary', value=str(self.stationary.stationary)),
            KeyValue(key='slip_events', value=str(self.slip.events)),
            KeyValue(key='lidar_ok', value=str(self.lidar_ok)),
            KeyValue(key='lidar_degenerate', value=str(self.degeneracy.degenerate)),
            KeyValue(key='lidar_forward_info', value=f'{self.degeneracy.info or 0.0:.3f}'),
        ]
        arr = DiagnosticArray(status=[st])
        arr.header.stamp = self.get_clock().now().to_msg()
        self.pub_diag.publish(arr)


def main():
    rclpy.init()
    node = OdomPreprocessor()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
