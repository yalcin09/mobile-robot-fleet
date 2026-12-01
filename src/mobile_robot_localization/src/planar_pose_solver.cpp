// Yalçın OLGAÇ

#include "mobile_robot_localization/planar_pose_solver.hpp"

#include <opencv2/calib3d.hpp>

#include <algorithm>
#include <cmath>
#include <limits>

namespace mobile_robot_localization
{

double wrapAngle(double a)
{
  return std::atan2(std::sin(a), std::cos(a));
}

namespace
{

Eigen::Matrix3d rotZ(double a)
{
  Eigen::Matrix3d R;
  R << std::cos(a), -std::sin(a), 0,
    std::sin(a), std::cos(a), 0,
    0, 0, 1;
  return R;
}

// R_map_base'in yaw'a göre türevi
Eigen::Matrix3d rotZDerivative(double a)
{
  Eigen::Matrix3d D;
  D << -std::sin(a), -std::cos(a), 0,
    std::cos(a), -std::sin(a), 0,
    0, 0, 0;
  return D;
}

double poseDistance(const Pose2D & a, const Pose2D & b)
{
  // yaw farkını ~1 m kol uzunluğuyla mesafeye çeviriyorum, kaba bir ölçü yeterli
  return std::hypot(a.x - b.x, a.y - b.y) + std::abs(wrapAngle(a.yaw - b.yaw));
}

}  // namespace

PlanarPoseSolver::PlanarPoseSolver(const CameraModel & camera, const SolverConfig & config)
: cam_(camera), cfg_(config)
{
}

std::optional<PlanarSolution> PlanarPoseSolver::solve(
  const std::vector<MarkerObservation> & observations) const
{
  std::vector<Correspondence> corr;
  std::vector<Pose2D> starts;
  for (const auto & obs : observations) {
    for (size_t k = 0; k < 4; ++k) {
      corr.push_back({obs.marker->corners_map[k], obs.pixels[k]});
    }
    const auto c = candidates(obs);
    starts.insert(starts.end(), c.begin(), c.end());
  }
  if (corr.size() < 4 || starts.empty()) {
    return std::nullopt;
  }

  // Adayları tüm köşelerdeki hataya göre sırala
  std::vector<std::pair<double, Pose2D>> scored;
  Eigen::VectorXd r;
  for (const auto & s : starts) {
    if (residuals(corr, s, r, nullptr)) {
      scored.emplace_back(r.squaredNorm(), s);
    }
  }
  std::sort(scored.begin(), scored.end(),
    [](const auto & a, const auto & b) {return a.first < b.first;});

  // Birbirinden farklı yaw'lardaki en iyi birkaç adaydan iyileştir
  std::vector<PlanarSolution> minima;
  std::vector<double> used_yaws;
  for (const auto & [cost, start] : scored) {
    if (static_cast<int>(used_yaws.size()) >= cfg_.num_starts) {
      break;
    }
    const bool similar = std::any_of(used_yaws.begin(), used_yaws.end(),
        [&](double y) {return std::abs(wrapAngle(y - start.yaw)) < 10.0 * M_PI / 180.0;});
    if (similar) {
      continue;
    }
    used_yaws.push_back(start.yaw);
    if (auto sol = refine(corr, start)) {
      minima.push_back(*sol);
    }
  }
  if (minima.empty()) {
    return std::nullopt;
  }

  std::sort(minima.begin(), minima.end(),
    [](const auto & a, const auto & b) {return a.rms_px < b.rms_px;});
  PlanarSolution best = minima.front();

  // Farklı bir yere yakınsamış ama neredeyse aynı iyilikte rakip var mı?
  for (size_t i = 1; i < minima.size(); ++i) {
    if (poseDistance(minima[i].pose, best.pose) < cfg_.ambiguity_min_separation) {
      continue;
    }
    best.rival_rms_px = minima[i].rms_px;
    best.ambiguous = minima[i].rms_px < best.rms_px + cfg_.ambiguity_margin_px;
    break;
  }
  return best;
}

std::vector<Pose2D> PlanarPoseSolver::candidates(const MarkerObservation & obs) const
{
  const MarkerInfo & marker = *obs.marker;
  const float h = static_cast<float>(marker.size / 2.0);
  const std::vector<cv::Point3f> obj = {{-h, h, 0.f}, {h, h, 0.f}, {h, -h, 0.f}, {-h, -h, 0.f}};
  std::vector<cv::Point2f> img;
  for (const auto & p : obs.pixels) {
    img.emplace_back(static_cast<float>(p.x()), static_cast<float>(p.y()));
  }
  const cv::Mat K = (cv::Mat_<double>(3, 3) << cam_.fx, 0, cam_.cx, 0, cam_.fy, cam_.cy, 0, 0, 1);

  std::vector<Pose2D> out;
  cv::Mat rvec, tvec;
  if (!cv::solvePnP(obj, img, K, cv::noArray(), rvec, tvec, false, cv::SOLVEPNP_SQPNP)) {
    return out;
  }

  // Aday 1: SQPNP'nin tam çözümü, robot yerde ve dik çıktıysa
  if (auto p = poseFromPnP(marker, rvec, tvec)) {
    out.push_back(*p);
  }

  // Aday 2: uzak marker'da SQPNP'nin rotasyonu bozuluyor ama marker merkezinin
  // kameraya göre konumu (tvec) sağlam kalıyor. Merkezin base'e göre konumu
  // belli olunca her yaw için x, y tek türlü belirleniyor; yaw'ı tarıyorum.
  const Eigen::Vector3d t_cam_marker(tvec.at<double>(0), tvec.at<double>(1), tvec.at<double>(2));
  const Eigen::Vector3d p_base = cam_.R_base_cam * t_cam_marker + cam_.t_base_cam;
  for (int deg = -180; deg < 180; deg += 3) {
    const double yaw = deg * M_PI / 180.0;
    const Eigen::Vector3d offset = rotZ(yaw) * p_base;
    out.push_back(Pose2D{marker.center_map.x() - offset.x(),
        marker.center_map.y() - offset.y(), yaw});
  }
  return out;
}

std::optional<Pose2D> PlanarPoseSolver::poseFromPnP(
  const MarkerInfo & marker, const cv::Mat & rvec, const cv::Mat & tvec) const
{
  cv::Mat R_cv;
  cv::Rodrigues(rvec, R_cv);
  Eigen::Matrix3d R_cam_aruco;
  for (int r = 0; r < 3; ++r) {
    for (int c = 0; c < 3; ++c) {
      R_cam_aruco(r, c) = R_cv.at<double>(r, c);
    }
  }
  const Eigen::Vector3d t_cam_aruco(tvec.at<double>(0), tvec.at<double>(1), tvec.at<double>(2));

  // map <- kamera <- base zinciri
  const Eigen::Matrix3d R_map_cam = marker.R_map_aruco * R_cam_aruco.transpose();
  const Eigen::Vector3d t_map_cam = marker.center_map - R_map_cam * t_cam_aruco;
  const Eigen::Matrix3d R_map_base = R_map_cam * cam_.R_base_cam.transpose();
  const Eigen::Vector3d t_map_base = t_map_cam - R_map_base * cam_.t_base_cam;

  const double tilt_deg =
    std::acos(std::clamp(R_map_base(2, 2), -1.0, 1.0)) * 180.0 / M_PI;
  if (std::abs(t_map_base.z()) > cfg_.max_init_height_error || tilt_deg > cfg_.max_init_tilt_deg) {
    return std::nullopt;
  }
  return Pose2D{t_map_base.x(), t_map_base.y(), std::atan2(R_map_base(1, 0), R_map_base(0, 0))};
}

std::optional<Eigen::Vector2d> PlanarPoseSolver::project(
  const Pose2D & pose, const Eigen::Vector3d & p_map) const
{
  const Eigen::Vector3d p_base =
    rotZ(pose.yaw).transpose() * (p_map - Eigen::Vector3d(pose.x, pose.y, 0));
  const Eigen::Vector3d p_cam = cam_.R_base_cam.transpose() * (p_base - cam_.t_base_cam);
  if (p_cam.z() < 0.05) {
    return std::nullopt;
  }
  return Eigen::Vector2d(cam_.fx * p_cam.x() / p_cam.z() + cam_.cx,
           cam_.fy * p_cam.y() / p_cam.z() + cam_.cy);
}

bool PlanarPoseSolver::residuals(
  const std::vector<Correspondence> & corr, const Pose2D & pose,
  Eigen::VectorXd & r, Eigen::MatrixXd * J) const
{
  const size_t n = corr.size();
  r.resize(2 * n);
  if (J) {
    J->resize(2 * n, 3);
  }
  const Eigen::Matrix3d R_mb = rotZ(pose.yaw);
  const Eigen::Matrix3d dR_mb = rotZDerivative(pose.yaw);
  const Eigen::Matrix3d R_cb = cam_.R_base_cam.transpose();
  const Eigen::Vector3d t_mb(pose.x, pose.y, 0.0);

  for (size_t i = 0; i < n; ++i) {
    const Eigen::Vector3d d = corr[i].point_map - t_mb;
    const Eigen::Vector3d p_cam = R_cb * (R_mb.transpose() * d - cam_.t_base_cam);
    if (p_cam.z() < 0.05) {
      return false;
    }
    const double iz = 1.0 / p_cam.z();
    r(2 * i) = cam_.fx * p_cam.x() * iz + cam_.cx - corr[i].pixel.x();
    r(2 * i + 1) = cam_.fy * p_cam.y() * iz + cam_.cy - corr[i].pixel.y();

    if (J) {
      // zincir kuralı: piksel <- p_cam <- p_base <- (x, y, yaw)
      Eigen::Matrix<double, 2, 3> d_pix_d_cam;
      d_pix_d_cam << cam_.fx * iz, 0, -cam_.fx * p_cam.x() * iz * iz,
        0, cam_.fy * iz, -cam_.fy * p_cam.y() * iz * iz;
      Eigen::Matrix3d d_base_d_state;
      d_base_d_state.col(0) = -R_mb.transpose().col(0);
      d_base_d_state.col(1) = -R_mb.transpose().col(1);
      d_base_d_state.col(2) = dR_mb.transpose() * d;
      J->block<2, 3>(2 * i, 0) = d_pix_d_cam * R_cb * d_base_d_state;
    }
  }
  return true;
}

std::optional<PlanarSolution> PlanarPoseSolver::refine(
  const std::vector<Correspondence> & corr, const Pose2D & initial) const
{
  Pose2D est = initial;
  Eigen::VectorXd r;
  Eigen::MatrixXd J;

  for (int it = 0; it < cfg_.max_iterations; ++it) {
    if (!residuals(corr, est, r, &J)) {
      return std::nullopt;
    }
    // Huber ağırlıkları: tek bir kötü köşe çözümü sürüklemesin
    Eigen::VectorXd w(r.size());
    for (int i = 0; i < r.size(); ++i) {
      const double a = std::abs(r(i));
      w(i) = a <= cfg_.huber_px ? 1.0 : cfg_.huber_px / a;
    }
    const Eigen::Matrix3d H = J.transpose() * w.asDiagonal() * J;
    const Eigen::Vector3d g = J.transpose() * w.asDiagonal() * r;
    const Eigen::Vector3d step = H.ldlt().solve(-g);
    if (!step.allFinite()) {
      return std::nullopt;
    }
    est.x += step(0);
    est.y += step(1);
    est.yaw = wrapAngle(est.yaw + step(2));
    if (step.head<2>().norm() < 1e-6 && std::abs(step(2)) < 1e-7) {
      break;
    }
  }

  if (!residuals(corr, est, r, &J)) {
    return std::nullopt;
  }
  PlanarSolution sol;
  sol.pose = est;
  sol.information = J.transpose() * J;
  sol.rms_px = std::sqrt(r.squaredNorm() / static_cast<double>(r.size()));
  if (sol.information.determinant() < 1e-12) {
    return std::nullopt;
  }
  return sol;
}

Eigen::Matrix3d poseCovariance(const PlanarSolution & sol, double pixel_sigma, double inflation)
{
  const double s = std::max(pixel_sigma, sol.rms_px);
  return sol.information.inverse() * s * s * inflation;
}

}  // namespace mobile_robot_localization
