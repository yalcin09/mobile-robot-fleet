/**
 * @file marker_localizer_node.cpp
 * @brief Haritadaki konumu bilinen marker'lardan robotun mutlak pozunu bulan node.
 *
 * Görüntü -> marker tespiti -> düzlemsel poz çözümü -> /marker_pose (map frame).
 * Çıktı global EKF'ye giriyor. Kamera ile base arasındaki dönüşüm TF'den okunuyor.
 *
 * Eski sürümde kamera offset'i elle yazılıydı ve marker frame'i world frame gibi
 * ele alınıyordu; robot konumu metrelerce yanlış çıkıyordu. Matematik artık
 * planar_pose_solver'da ve test ediliyor.
 *
 * Yayınlar:
 *   /marker_pose        PoseWithCovarianceStamped (map)
 *   /marker_detections  Int32, o karede kullanılan marker sayısı
 *   /initialpose        publish_initialpose=true ise ilk tespitte bir kez
 *                       (slam_toolbox lokalizasyon modunu başlatmak için)
 *
 * @author Yalçın OLGAÇ
 */

#include "mobile_robot_localization/marker_detector.hpp"
#include "mobile_robot_localization/marker_map.hpp"
#include "mobile_robot_localization/planar_pose_solver.hpp"

#include <cv_bridge/cv_bridge.hpp>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/image_encodings.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <std_msgs/msg/int32.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include <opencv2/calib3d.hpp>
#include <opencv2/imgproc.hpp>

#include <memory>
#include <optional>
#include <string>
#include <vector>

namespace mobile_robot_localization
{

// Launch'tan gelen ayarlar tek yerde.
struct LocalizerParams
{
  std::string marker_map_file;
  double default_marker_size{0.3};
  int dictionary_id{10};               // DICT_6X6_250
  std::string map_frame{"map"};
  std::string base_frame{"base_footprint"};
  std::string camera_frame;            // boşsa görüntünün frame_id'si
  std::string image_topic{"camera/ir_left/image"};
  std::string camera_info_topic{"camera/ir_left/camera_info"};
  double max_distance{6.0};            // bundan uzak marker'ı kullanma [m]
  double min_perimeter_px{80.0};       // bundan küçük görünen marker'ı kullanma
  double max_rms_px{2.0};              // çözüm sonrası izin verilen yeniden projeksiyon hatası
  double pixel_sigma{0.7};
  double covariance_inflation{4.0};
  double min_position_std{0.01};
  double min_yaw_std{0.005};
  double max_rate_hz{10.0};
  bool use_clahe{false};
  bool publish_initialpose{false};
  // Tek marker'lı çözümde: marker'a bu açıdan daha eğik bakılıyorsa (yüzey normali ile
  // bakış doğrultusu arası) yön güvenilmez. Kolonlardaki marker'lara şeritten yandan
  // bakınca çözüm yönü 70-80 derece yanlış, üstelik küçük belirsizlikle veriyordu.
  double max_single_view_angle_deg{55.0};
  // Tek marker'lı çözümün yönü robotun mevcut yönünden bu kadar farklıysa reddet.
  // Çok marker'lı çözümler (ve yeniden lokalizasyon) bu kontrolden muaf.
  double max_single_yaw_jump_deg{30.0};
  // m, bundan belirsiz çözümü yayınlama. Orta kalitedeki (σ ~1 m) ölçümler EKF'nin
  // uzun yolda büyüyen belirsizliğini yine de düşürüyor; sadece işe yaramayanlar atılıyor.
  // (Sıfırlama kararı için bekçi ayrıca σ <= 0.3 m arıyor.)
  double max_publish_std{1.2};
  SolverConfig solver;
};

class MarkerLocalizerNode : public rclcpp::Node
{
public:
  explicit MarkerLocalizerNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions())
  : Node("marker_localizer", options)
  {
    readParameters();
    markers_ = loadMarkerMap(p_.marker_map_file, p_.default_marker_size);
    detector_ = std::make_unique<MarkerDetector>(p_.dictionary_id);

    tf_buffer_ = std::make_shared<tf2_ros::Buffer>(get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

    pose_pub_ = create_publisher<geometry_msgs::msg::PoseWithCovarianceStamped>("marker_pose", 10);
    count_pub_ = create_publisher<std_msgs::msg::Int32>("marker_detections", 10);
    initialpose_pub_ =
      create_publisher<geometry_msgs::msg::PoseWithCovarianceStamped>("initialpose", 1);

    info_sub_ = create_subscription<sensor_msgs::msg::CameraInfo>(
      p_.camera_info_topic, rclcpp::SensorDataQoS(),
      [this](sensor_msgs::msg::CameraInfo::ConstSharedPtr m) {onCameraInfo(*m);});
    image_sub_ = create_subscription<sensor_msgs::msg::Image>(
      p_.image_topic, rclcpp::SensorDataQoS(),
      [this](sensor_msgs::msg::Image::ConstSharedPtr m) {onImage(m);});

    RCLCPP_INFO(get_logger(), "%zu marker yüklendi (%s)", markers_.size(),
      p_.marker_map_file.c_str());
  }

private:
  // Parametreleri okur. marker haritası verilmemişse node başlamaz.
  void readParameters()
  {
    p_.marker_map_file = declare_parameter<std::string>("world_config_file", "");
    p_.default_marker_size = declare_parameter<double>("marker_size", p_.default_marker_size);
    p_.dictionary_id = declare_parameter<int>("dictionary_id", p_.dictionary_id);
    p_.map_frame = declare_parameter<std::string>("map_frame", p_.map_frame);
    p_.base_frame = declare_parameter<std::string>("base_frame", p_.base_frame);
    p_.camera_frame = declare_parameter<std::string>("camera_frame", "");
    p_.image_topic = declare_parameter<std::string>("image_topic", p_.image_topic);
    p_.camera_info_topic = declare_parameter<std::string>("camera_info_topic", p_.camera_info_topic);
    p_.max_distance = declare_parameter<double>("max_distance", p_.max_distance);
    p_.min_perimeter_px = declare_parameter<double>("min_marker_perimeter_px", p_.min_perimeter_px);
    p_.max_rms_px = declare_parameter<double>("max_reprojection_rms_px", p_.max_rms_px);
    p_.pixel_sigma = declare_parameter<double>("pixel_sigma", p_.pixel_sigma);
    p_.covariance_inflation = declare_parameter<double>("covariance_inflation", p_.covariance_inflation);
    p_.min_position_std = declare_parameter<double>("min_position_std", p_.min_position_std);
    p_.min_yaw_std = declare_parameter<double>("min_yaw_std", p_.min_yaw_std);
    p_.max_rate_hz = declare_parameter<double>("max_publish_rate", p_.max_rate_hz);
    p_.use_clahe = declare_parameter<bool>("use_clahe", p_.use_clahe);
    p_.publish_initialpose = declare_parameter<bool>("publish_initialpose", p_.publish_initialpose);
    p_.max_single_view_angle_deg =
      declare_parameter<double>("max_single_view_angle_deg", p_.max_single_view_angle_deg);
    p_.max_single_yaw_jump_deg =
      declare_parameter<double>("max_single_yaw_jump_deg", p_.max_single_yaw_jump_deg);
    p_.max_publish_std = declare_parameter<double>("max_publish_std", p_.max_publish_std);
    p_.solver.max_init_height_error =
      declare_parameter<double>("max_init_height_error", p_.solver.max_init_height_error);
    p_.solver.max_init_tilt_deg =
      declare_parameter<double>("max_init_tilt_deg", p_.solver.max_init_tilt_deg);
    if (p_.marker_map_file.empty()) {
      throw std::runtime_error("world_config_file parametresi verilmeli (marker_map.yaml yolu)");
    }
  }

  // Kamera iç parametrelerini ilk mesajda alır, sonra değişmediğini varsayar.
  void onCameraInfo(const sensor_msgs::msg::CameraInfo & msg)
  {
    if (!K_.empty()) {
      return;
    }
    K_ = (cv::Mat_<double>(3, 3) << msg.k[0], msg.k[1], msg.k[2], msg.k[3], msg.k[4],
      msg.k[5], msg.k[6], msg.k[7], msg.k[8]);
    D_ = msg.d.empty() ? cv::Mat::zeros(5, 1, CV_64F) : cv::Mat(msg.d, true);
    RCLCPP_INFO(get_logger(), "kamera: fx=%.1f fy=%.1f cx=%.1f cy=%.1f",
      msg.k[0], msg.k[4], msg.k[2], msg.k[5]);
  }

  // base -> kamera optik frame dönüşümünü TF'den bir kez okuyup çözücüyü kurar.
  bool ensureSolver(const std::string & image_frame)
  {
    if (solver_) {
      return true;
    }
    if (K_.empty()) {
      return false;
    }
    const std::string cam_frame = p_.camera_frame.empty() ? image_frame : p_.camera_frame;
    geometry_msgs::msg::TransformStamped tf;
    try {
      tf = tf_buffer_->lookupTransform(p_.base_frame, cam_frame, tf2::TimePointZero);
    } catch (const tf2::TransformException & e) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "TF %s -> %s yok: %s",
        p_.base_frame.c_str(), cam_frame.c_str(), e.what());
      return false;
    }
    CameraModel cam;
    cam.fx = K_.at<double>(0, 0);
    cam.fy = K_.at<double>(1, 1);
    cam.cx = K_.at<double>(0, 2);
    cam.cy = K_.at<double>(1, 2);
    const auto & q = tf.transform.rotation;
    const auto & t = tf.transform.translation;
    cam.R_base_cam = Eigen::Quaterniond(q.w, q.x, q.y, q.z).toRotationMatrix();
    cam.t_base_cam = Eigen::Vector3d(t.x, t.y, t.z);
    solver_ = std::make_unique<PlanarPoseSolver>(cam, p_.solver);
    RCLCPP_INFO(get_logger(), "kamera konumu (%s): [%.3f %.3f %.3f]", cam_frame.c_str(),
      t.x, t.y, t.z);
    return true;
  }

  // Her karede: tespit, gözlem toplama, çözüm, kalite kontrolü, yayın.
  void onImage(const sensor_msgs::msg::Image::ConstSharedPtr & msg)
  {
    const rclcpp::Time stamp(msg->header.stamp);
    if (!ensureSolver(msg->header.frame_id) || rateLimited(stamp)) {
      return;
    }

    cv::Mat gray;
    try {
      gray = cv_bridge::toCvShare(msg, sensor_msgs::image_encodings::MONO8)->image;
    } catch (const cv_bridge::Exception & e) {
      RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 5000, "cv_bridge: %s", e.what());
      return;
    }
    if (p_.use_clahe) {
      cv::Mat eq;
      cv::createCLAHE(2.0, cv::Size(8, 8))->apply(gray, eq);
      gray = eq;
    }

    double nearest = 0.0;
    const auto observations = collectObservations(detector_->detect(gray), nearest);

    std::optional<PlanarSolution> sol;
    if (!observations.empty()) {
      sol = solver_->solve(observations);
    }
    if (sol && sol->rms_px > p_.max_rms_px) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
        "marker çözümü reddedildi: rms=%.2f px (limit %.2f)", sol->rms_px, p_.max_rms_px);
      sol.reset();
    }
    if (sol && sol->ambiguous) {
      // tek ve uzak marker'da marker'ın iki yanında eşdeğer iki çözüm olabiliyor
      RCLCPP_DEBUG(get_logger(), "belirsiz çözüm atlandı: rms=%.2f rakip=%.2f px",
        sol->rms_px, sol->rival_rms_px);
      sol.reset();
    }
    const int used = static_cast<int>(observations.size());
    if (sol && used == 1 && !singleMarkerTrusted(*sol, *observations.front().marker)) {
      sol.reset();
    }
    if (sol) {
      // Çok belirsiz çözüm EKF'ye de bekçiye de yarar sağlamıyor (EKF kapısı zaten
      // reddediyor); yayınlama. Kısmen kapanmış marker'da σ 1-2 m çıkıyordu.
      const Eigen::Matrix3d c = poseCovariance(*sol, p_.pixel_sigma, p_.covariance_inflation);
      if (std::sqrt(std::max(c(0, 0), c(1, 1))) > p_.max_publish_std) {
        sol.reset();
      }
    }

    std_msgs::msg::Int32 count;
    count.data = sol ? used : 0;
    count_pub_->publish(count);
    if (!sol) {
      return;
    }
    publishPose(*sol, msg->header.stamp, used, nearest);
    last_pub_stamp_ = stamp;
  }

  // Tek marker'lı çözümün yönü güvenilir mi: bakış açısı ve robotun mevcut yönü.
  bool singleMarkerTrusted(const PlanarSolution & sol, const MarkerInfo & m)
  {
    const Eigen::Vector3d n = m.R_map_aruco.col(2);          // marker yüzey normali
    const Eigen::Vector2d v(sol.pose.x - m.center_map.x(), sol.pose.y - m.center_map.y());
    const double nxy = std::hypot(n.x(), n.y());
    if (v.norm() > 1e-6 && nxy > 1e-6) {
      const double cos_angle = std::abs(n.x() * v.x() + n.y() * v.y()) / (v.norm() * nxy);
      if (cos_angle < std::cos(p_.max_single_view_angle_deg * M_PI / 180.0)) {
        RCLCPP_DEBUG(get_logger(), "tek marker'a eğik bakış (%.0f°), atlandı",
          std::acos(cos_angle) * 180.0 / M_PI);
        return false;
      }
    }
    try {
      const auto tf = tf_buffer_->lookupTransform(p_.map_frame, p_.base_frame, tf2::TimePointZero);
      const auto & q = tf.transform.rotation;
      const double yaw = std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
      const double diff = std::remainder(sol.pose.yaw - yaw, 2.0 * M_PI);
      if (std::abs(diff) > p_.max_single_yaw_jump_deg * M_PI / 180.0) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 3000,
          "tek marker'lı çözüm yönü mevcut yönden %.0f° farklı, atlandı",
          std::abs(diff) * 180.0 / M_PI);
        return false;
      }
    } catch (const tf2::TransformException &) {
      // henüz map -> base yok (açılış): sadece bakış açısı kontrolü yeterli
    }
    return true;
  }

  // Aynı stamp aralığında çok sık yayın yapmamak için (EKF'yi boğmasın).
  bool rateLimited(const rclcpp::Time & stamp) const
  {
    return p_.max_rate_hz > 0.0 && last_pub_stamp_ &&
           (stamp - *last_pub_stamp_).seconds() < 1.0 / p_.max_rate_hz;
  }

  // Bilinen, yeterince büyük görünen ve yakın marker'ları çözücüye uygun hale getirir.
  // Uzaklığı marker'ın görüntüdeki boyutundan kabaca hesaplıyorum (d ≈ f·s / kenar_px).
  std::vector<MarkerObservation> collectObservations(const std::vector<Detection> & detections,
                                                     double & nearest) const
  {
    std::vector<MarkerObservation> out;
    nearest = 1e9;
    const double f = K_.at<double>(0, 0);
    for (const auto & det : detections) {
      const auto it = markers_.find(det.id);
      if (it == markers_.end()) {
        continue;
      }
      const double perimeter = cv::arcLength(det.corners, true);
      const double approx_dist = f * it->second.size / (perimeter / 4.0);
      if (perimeter < p_.min_perimeter_px || approx_dist > p_.max_distance) {
        continue;
      }
      // distorsiyonu baştan kaldırıyorum, çözücü düz pinhole ile çalışıyor
      std::vector<cv::Point2f> undist;
      cv::undistortPoints(det.corners, undist, K_, D_, cv::noArray(), K_);
      MarkerObservation obs{&it->second, {}};
      for (size_t k = 0; k < 4; ++k) {
        obs.pixels[k] = Eigen::Vector2d(undist[k].x, undist[k].y);
      }
      out.push_back(obs);
      nearest = std::min(nearest, approx_dist);
    }
    return out;
  }

  // Çözümü kovaryansıyla map frame'inde yayınlar.
  void publishPose(const PlanarSolution & sol, const builtin_interfaces::msg::Time & stamp,
                   int used, double nearest)
  {
    Eigen::Matrix3d cov = poseCovariance(sol, p_.pixel_sigma, p_.covariance_inflation);
    cov(0, 0) = std::max(cov(0, 0), p_.min_position_std * p_.min_position_std);
    cov(1, 1) = std::max(cov(1, 1), p_.min_position_std * p_.min_position_std);
    cov(2, 2) = std::max(cov(2, 2), p_.min_yaw_std * p_.min_yaw_std);

    geometry_msgs::msg::PoseWithCovarianceStamped out;
    out.header.stamp = stamp;
    out.header.frame_id = p_.map_frame;
    out.pose.pose.position.x = sol.pose.x;
    out.pose.pose.position.y = sol.pose.y;
    out.pose.pose.orientation.z = std::sin(sol.pose.yaw / 2.0);
    out.pose.pose.orientation.w = std::cos(sol.pose.yaw / 2.0);

    // covariance sırası: x y z roll pitch yaw. z, roll, pitch kullanılmıyor.
    const int idx[3] = {0, 1, 5};
    for (int r = 0; r < 3; ++r) {
      for (int c = 0; c < 3; ++c) {
        out.pose.covariance[idx[r] * 6 + idx[c]] = cov(r, c);
      }
    }
    out.pose.covariance[2 * 6 + 2] = 1e3;
    out.pose.covariance[3 * 6 + 3] = 1e3;
    out.pose.covariance[4 * 6 + 4] = 1e3;
    pose_pub_->publish(out);

    if (p_.publish_initialpose && !initialpose_sent_) {
      initialpose_pub_->publish(out);
      initialpose_sent_ = true;
    }

    RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 2000,
      "marker poz: x=%.3f y=%.3f yaw=%.1f°  σxy=%.3f m σyaw=%.2f°  n=%d rms=%.2f px d=%.1f m",
      sol.pose.x, sol.pose.y, sol.pose.yaw * 180.0 / M_PI,
      std::sqrt(std::max(cov(0, 0), cov(1, 1))), std::sqrt(cov(2, 2)) * 180.0 / M_PI,
      used, sol.rms_px, nearest);
  }

  LocalizerParams p_;
  MarkerMap markers_;
  std::unique_ptr<MarkerDetector> detector_;
  std::unique_ptr<PlanarPoseSolver> solver_;
  cv::Mat K_, D_;
  std::optional<rclcpp::Time> last_pub_stamp_;
  bool initialpose_sent_{false};

  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr image_sub_;
  rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr info_sub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr pose_pub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr initialpose_pub_;
  rclcpp::Publisher<std_msgs::msg::Int32>::SharedPtr count_pub_;
};

}  // namespace mobile_robot_localization

// Bileşen olarak kayıtlı: filoda robotun diğer düğümleriyle tek süreçte (konteyner)
// çalışıyor; tek başına çalıştırmak için CMake aynı adla bir yürütülebilir de üretiyor.
#include <rclcpp_components/register_node_macro.hpp>
RCLCPP_COMPONENTS_REGISTER_NODE(mobile_robot_localization::MarkerLocalizerNode)
