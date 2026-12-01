// Zemin robotu için marker köşelerinden (x, y, yaw) poz çözücü.
//
// Neden 6-DoF değil:
//   Tek marker'dan solvePnP ile tam poz alınca, marker uzaktayken ya da karşıdan
//   bakınca "planar ambiguity" yüzünden yaw 10-20 derece zıplayabiliyor. Robot
//   zeminde; kamera yüksekliği ve roll/pitch URDF'den belli, bilinmeyen sadece
//   x, y, yaw. Problemi buna indirgeyince hem daha kararlı hem de daha az
//   bilinmeyenli oluyor.
//
// Uzak ve tek marker'da yine de marker'ın iki yanında birbirine çok yakın hatalı
// iki çözüm olabiliyor (fiziksel bir sınır, marker küçük görünüyor). Bu yüzden
// birkaç farklı başlangıçtan iyileştirme yapıp ikinci bir güçlü çözüm varsa
// sonucu "ambiguous" işaretliyorum; node bunu yayınlamıyor.
//
// Akış (solve):
//   1. her marker için başlangıç adayları: SQPNP + marker uzaklığıyla yaw taraması
//   2. adayları tüm köşelerde değerlendir, en iyi birkaç farklı yaw'ı seç
//   3. her birini Gauss-Newton ile iyileştir (Huber ağırlıklı)
//   4. en iyiyi al, rakip çözüm varsa ambiguous işaretle
//   5. kovaryans: Σ = σ² (JᵀJ)⁻¹
//
// ROS'a bağımlı değil, test edilebilsin diye ayrı tuttum.
//
// Yalçın OLGAÇ

#pragma once

#include "mobile_robot_localization/marker_map.hpp"

#include <Eigen/Dense>
#include <opencv2/core.hpp>

#include <array>
#include <optional>
#include <vector>

namespace mobile_robot_localization
{

struct Pose2D
{
  double x{0.0};
  double y{0.0};
  double yaw{0.0};
};

// Distorsiyonu kaldırılmış pinhole kamera ve base_footprint'e göre konumu.
// p_base = R_base_cam * p_cam + t_base_cam  (cam = optik frame)
struct CameraModel
{
  double fx{0.0}, fy{0.0}, cx{0.0}, cy{0.0};
  Eigen::Matrix3d R_base_cam{Eigen::Matrix3d::Identity()};
  Eigen::Vector3d t_base_cam{Eigen::Vector3d::Zero()};
};

// Bir karede görülen tek marker: haritadaki tanımı ve görüntüdeki köşeleri
// (distorsiyonsuz piksel, OpenCV köşe sırası).
struct MarkerObservation
{
  const MarkerInfo * marker;
  std::array<Eigen::Vector2d, 4> pixels;
};

struct SolverConfig
{
  double max_init_height_error{0.35};  // SQPNP adayında base'in yerden max sapması [m]
  double max_init_tilt_deg{20.0};      // SQPNP adayında gövdenin max yatıklığı
  double huber_px{1.5};                // bu kadar pikselden büyük hatanın ağırlığı azalır
  int max_iterations{15};
  int num_starts{6};                   // kaç farklı başlangıçtan iyileştirme yapılacağı
  double ambiguity_margin_px{0.35};    // rakip çözümün rms'i bu kadar yakınsa belirsiz
  double ambiguity_min_separation{0.05};  // bundan yakın çözümler aynı sayılır [m]
};

struct PlanarSolution
{
  Pose2D pose;
  Eigen::Matrix3d information{Eigen::Matrix3d::Zero()};  // JᵀJ, [x y yaw]
  double rms_px{0.0};
  bool ambiguous{false};
  double rival_rms_px{-1.0};           // en güçlü rakip çözümün rms'i (yoksa -1)
};

class PlanarPoseSolver
{
public:
  PlanarPoseSolver(const CameraModel & camera, const SolverConfig & config);

  // Bir karedeki tüm marker gözlemlerinden poz çözer. Hiç geçerli çözüm yoksa boş döner.
  std::optional<PlanarSolution> solve(const std::vector<MarkerObservation> & observations) const;

  // Map'teki bir noktanın verilen pozda görüntüye izdüşümü. Nokta kameranın
  // arkasındaysa boş döner.
  std::optional<Eigen::Vector2d> project(const Pose2D & pose, const Eigen::Vector3d & p_map) const;

private:
  struct Correspondence
  {
    Eigen::Vector3d point_map;
    Eigen::Vector2d pixel;
  };

  // Tek marker için başlangıç adayları (SQPNP + yaw taraması).
  std::vector<Pose2D> candidates(const MarkerObservation & obs) const;

  // SQPNP sonucunu base pozuna çevirir. Base havada ya da gövde yatık çıkarsa boş döner.
  std::optional<Pose2D> poseFromPnP(const MarkerInfo & marker, const cv::Mat & rvec,
                                    const cv::Mat & tvec) const;

  // Verilen başlangıçtan Gauss-Newton. Başarısızsa boş döner.
  std::optional<PlanarSolution> refine(const std::vector<Correspondence> & corr,
                                       const Pose2D & initial) const;

  // Artık vektörü ve (istenirse) Jacobian. Nokta kamera arkasına düşerse false.
  bool residuals(const std::vector<Correspondence> & corr, const Pose2D & pose,
                 Eigen::VectorXd & r, Eigen::MatrixXd * J) const;

  CameraModel cam_;
  SolverConfig cfg_;
};

// Çözümün [x y yaw] kovaryansı. pixel_sigma köşe ölçüm gürültüsü, inflation
// modellenmeyen hatalar için (marker montaj toleransı, kalibrasyon) çarpan.
Eigen::Matrix3d poseCovariance(const PlanarSolution & sol, double pixel_sigma, double inflation);

double wrapAngle(double a);

}  // namespace mobile_robot_localization
